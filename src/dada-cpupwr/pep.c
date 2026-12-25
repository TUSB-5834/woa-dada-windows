#include "cpupower.h"

static LONG FindCore(PCUNICODE_STRING id) {
    static const PCWSTR names[] = {L"\\_SB.CPU", L"\\_SB_.CPU",
                                   L"ACPI\\QUALCOMM_-_ARMV8_(64-BIT)_FAMILY_8_MODEL_1_REVISION_404\\"};
    if (!id || !id->Buffer)
        return -1;
    for (ULONG i = 0; i < RTL_NUMBER_OF(names); i++) {
        UNICODE_STRING prefix;
        RtlInitUnicodeString(&prefix, names[i]);
        if (id->Length == prefix.Length + sizeof(WCHAR) && RtlPrefixUnicodeString(&prefix, id, TRUE)) {
            WCHAR number = id->Buffer[prefix.Length / sizeof(WCHAR)];
            if (number >= L'0' && number <= L'7')
                return (LONG)(number - L'0');
        }
    }
    return -1;
}
static SM_CORE *CoreHandle(PEPHANDLE handle) {
    ULONG_PTR offset = (ULONG_PTR)handle - (ULONG_PTR)Sm.Core;
    return offset < sizeof(Sm.Core) && offset % sizeof(SM_CORE) == 0 ? (SM_CORE *)handle : NULL;
}

BOOLEAN SmDeviceNotification(ULONG notification, PVOID data) {
    LONG core;
    switch (notification) {
    case PEP_DPM_PREPARE_DEVICE:
    case PEP_DPM_ABANDON_DEVICE: {
        PPEP_PREPARE_DEVICE prepare = data;
        core = FindCore(prepare->DeviceId);
        prepare->DeviceAccepted = (core >= 0);
        /* Recognition of the notification is separate from ownership. */
        return TRUE;
    }
    case PEP_DPM_REGISTER_DEVICE: {
        PPEP_REGISTER_DEVICE registration = data;
        core = FindCore(registration->DeviceId);
        if (core < 0) {
            registration->DeviceHandle = NULL;
            registration->DeviceAccepted = PepDeviceNotAccepted;
            return TRUE;
        }
        Sm.Core[core].KernelHandle = registration->KernelHandle;
        registration->DeviceHandle = (PEPHANDLE)&Sm.Core[core];
        registration->DeviceAccepted = PepDeviceAccepted;
        InterlockedOr(&Sm.RegisteredMask, 1 << core);
        if (Sm.RegisteredMask == 255)
            KeSetEvent(&Sm.Wake, 0, FALSE);
        return TRUE;
    }
    case PEP_DPM_UNREGISTER_DEVICE: {
        PPEP_UNREGISTER_DEVICE registration = data;
        SM_CORE *item = CoreHandle(registration->DeviceHandle);
        if (item) {
            item->KernelHandle = NULL;
            InterlockedAnd(&Sm.RegisteredMask, ~(1 << item->Number));
        }
        return TRUE;
    }
    case PEP_DPM_DEVICE_IDLE_CONSTRAINTS: {
        PPEP_DEVICE_PLATFORM_CONSTRAINTS constraints = data;
        if (!constraints || !CoreHandle(constraints->DeviceHandle))
            return FALSE;
        for (ULONG i = 0; i < constraints->PlatformStateCount; i++)
            constraints->MinimumDStates[i] = PowerDeviceD0;
        return TRUE;
    }
    case PEP_DPM_COMPONENT_IDLE_CONSTRAINTS: {
        PPEP_COMPONENT_PLATFORM_CONSTRAINTS constraints = data;
        if (!constraints || !CoreHandle(constraints->DeviceHandle))
            return FALSE;
        for (ULONG i = 0; i < constraints->PlatformStateCount; i++)
            constraints->MinimumFStates[i] = 0u;
        return TRUE;
    }
    case PEP_DPM_DEVICE_POWER_STATE: {
        PPEP_DEVICE_POWER_STATE power = data;
        if (!CoreHandle(power->DeviceHandle))
            return FALSE;
        power->Complete = TRUE;
        return TRUE;
    }
    case PEP_DPM_DEVICE_STARTED:
        return TRUE;
    case PEP_DPM_NOTIFY_COMPONENT_IDLE_STATE: {
        PPEP_NOTIFY_COMPONENT_IDLE_STATE state = data;
        if (state->IdleState != 0)
            return FALSE;
        state->Completed = TRUE;
        return TRUE;
    }
    case PEP_DPM_SYSTEM_LATENCY_UPDATE:
        if (data)
            Sm.SystemLatency = ((PPEP_SYSTEM_LATENCY)data)->Latency;
        return TRUE;
    case PEP_DPM_WORK: {
        PPEP_WORK work = data;
        work->WorkInformation = NULL;
        work->NeedWork = FALSE;
        return TRUE;
    }
    case PEP_DPM_POWER_CONTROL_REQUEST: {
        PPEP_POWER_CONTROL_REQUEST request = data;
        request->Status = STATUS_NOT_SUPPORTED;
        request->BytesReturned = 0;
        return TRUE;
    }
    case PEP_DPM_POWER_CONTROL_COMPLETE:
        return TRUE;
    default:
        return FALSE;
    }
}

static __forceinline BOOLEAN SmCoreInBounceCooldown(ULONG cpu, ULONGLONG now) {
    ULONGLONG until = Sm.PsciBounceUntil[cpu];
    return until != 0ULL && now < until;
}

/* Executes PSCI CPU_SUSPEND for C4/CL5/SS3 and guards against QTEE immediate-return
 * bounces (rc==0 in <15 us with ISR_EL1==0). Real SM8750 C4 exit latency is
 * >=31 us (Prime) / >=62 us (Perf), so a <15 us no-IRQ return means firmware
 * aborted retention without sleeping. Falling back to WFI in-place prevents a
 * 60k-195k/s PoIdle SMC + HROS IPI storm (~500 mW waste) while automatically
 * re-probing every 500 ms so C4/CL5/SS3 resumes as soon as firmware allows it.
 * kind: 0 = C4, 1 = CL5, 2 = SS3 (apps-pc).
 * Returns: 0 = hardware sleep, 1 = bounced/cooldown WFI sleep, <0 = PSCI err. */
static __forceinline VOID SmClearGicrWaker(ULONG cpu) {
    PUCHAR gicr = Sm.Gicr;
    if (!gicr || cpu >= 8u)
        return;
    volatile ULONG *wkr = (volatile ULONG *)(gicr + (SIZE_T)cpu * 0x40000u + 0x14u);
    ULONG w = READ_REGISTER_ULONG(wkr);
    if ((w & 2u) != 0u) {
        WRITE_REGISTER_ULONG(wkr, w & ~2u);
        __dsb(_ARM64_BARRIER_SY);
        for (ULONG k = 0; k < 4000u; k++) {
            if ((READ_REGISTER_ULONG(wkr) & 4u) == 0u)
                break;
        }
        InterlockedIncrement(&Sm.GicrWakeFixes);
    }
}

static __forceinline LONG SmPsciSleepChecked(ULONG cpu, ULONG state, UCHAR kind) {
    ULONGLONG now = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 2)); /* CNTVCT_EL0 @ 19.2 MHz */
    if (SmCoreInBounceCooldown(cpu, now)) {
        SmClearGicrWaker(cpu);
        InterlockedIncrement(&Sm.PsciBounceSkipped[cpu]);
        __dsb(_ARM64_BARRIER_SY);
        __wfi();
        return 1;
    }
    LONG rc = SmPsci(SM_CPU_SUSPEND, state);
    SmClearGicrWaker(cpu);
    if (rc == 0) {
        ULONGLONG after = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 2));
        ULONGLONG dt = after - now;
        ULONGLONG isr = _ReadStatusReg(ARM64_SYSREG(3, 0, 12, 1, 0)); /* ISR_EL1 */
        if (dt < 288ULL && isr == 0ULL) {
            InterlockedExchange(&Sm.LastBounceState, (LONG)state);
            InterlockedExchange(&Sm.LastBounceDt, (LONG)dt);
            InterlockedExchange(&Sm.LastBounceCpu, (LONG)cpu);
            LONG streak = InterlockedIncrement(&Sm.PsciBounceStreak[cpu]);
            InterlockedIncrement(&Sm.PsciBounceCount[cpu]);
            if (streak >= 4) {
                Sm.PsciBounceUntil[cpu] = after + 9600000ULL; /* 500 ms @ 19.2 MHz */
                InterlockedExchange(&Sm.PsciBounceStreak[cpu], 0);
            }
            __dsb(_ARM64_BARRIER_SY);
            __wfi();
            return 1;
        }
        if (Sm.PsciBounceStreak[cpu] != 0)
            InterlockedExchange(&Sm.PsciBounceStreak[cpu], 0);
        if (Sm.PsciBounceUntil[cpu] != 0ULL)
            Sm.PsciBounceUntil[cpu] = 0ULL;
        if (kind == 2u)
            InterlockedIncrement(&Sm.AppsPcEntries);
        else if (kind == 1u)
            InterlockedIncrement(&Sm.ClusterIdleEntries[SmDomain(cpu)]);
        else
            InterlockedIncrement(&Sm.RetentionEntries);
        return 0;
    }
    return rc;
}

static BOOLEAN SmFillStateName(PPEP_PPM_QUERY_STATE_NAME query, PCWSTR text, USHORT chars_with_nul) {
    if (!query)
        return FALSE;
    if (!query->Name) {
        query->NameSize = chars_with_nul;
        return TRUE;
    }
    if (query->NameSize < chars_with_nul) {
        query->NameSize = chars_with_nul;
        return FALSE;
    }
    RtlCopyMemory(query->Name, text, (SIZE_T)chars_with_nul * sizeof(WCHAR));
    query->NameSize = chars_with_nul;
    return TRUE;
}

BOOLEAN SmProcessorNotification(PEPHANDLE handle, ULONG notification, PVOID data) {
    SM_CORE *core = CoreHandle(handle);
    ULONG domain, index, i;
    /* Platform queries are not addressed to an individual processor. */
    if (notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATES) {
        if (!data)
            return FALSE;
        /* PoFx queries PlatformStateCount during PoFxRegisterPlugin, BEFORE CPU0..7 register.
         * Coordinated/platform state details & TargetProcessor handles are queried later after
         * all processors have completed PEP_DPM_REGISTER_DEVICE. */
        ULONG count = Sm.PlatformIdleSupported ? 1u : 0u;
        Sm.PlatformStateCount = count;
        ((PPEP_PPM_QUERY_PLATFORM_STATES)data)->PlatformStateCount = count;
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_COORDINATED_STATES) {
        PPEP_PPM_QUERY_COORDINATED_STATES states = data;
        if (!states || Sm.PlatformStateCount == 0u || states->Count != 1u)
            return FALSE;
        RtlZeroMemory(&states->States[0], sizeof(states->States[0]));
        /* Live dada DTB cluster-ss3 ("apps-pc"): exit 4400 us, min-residency 10150 us. */
        states->States[0].Latency = 44000u;
        states->States[0].BreakEvenDuration = 101500u;
        states->States[0].DependencyCount = 8u;
        states->States[0].MaximumDependencySize = 2u;
        Sm.PlatformIdleMode = 2u;
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_COORDINATED_DEPENDENCY) {
        PPEP_PPM_QUERY_COORDINATED_DEPENDENCY dep = data;
        if (!dep || Sm.PlatformStateCount == 0u || dep->StateIndex != 0u || dep->DependencyIndex >= 8u ||
            dep->DependencySize < 1u || !Sm.Core[dep->DependencyIndex].KernelHandle)
            return FALSE;
        dep->TargetProcessor = Sm.Core[dep->DependencyIndex].KernelHandle;
        PEP_COORDINATED_DEPENDENCY_OPTION *opts = dep->Options;
        /* Processor states have WakesSpuriously=TRUE, so PoFx requires LooseDependency=TRUE. */
        opts[0].ExpectedStateIndex = 1u; /* C4_Ret */
        opts[0].LooseDependency = TRUE;
        opts[0].InitiatingState = TRUE;
        opts[0].DependentState = TRUE;
        if (dep->DependencySize >= 2u) {
            opts[1].ExpectedStateIndex = 2u; /* CL5_PllOff */
            opts[1].LooseDependency = TRUE;
            opts[1].InitiatingState = TRUE;
            opts[1].DependentState = TRUE;
            dep->DependencySizeUsed = 2u;
        } else {
            dep->DependencySizeUsed = 1u;
        }
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATE) {
        PPEP_PPM_QUERY_PLATFORM_STATE query = data;
        if (!query || Sm.PlatformStateCount == 0u || query->StateIndex != 0u ||
            query->State.DependencyArrayCount < 8u)
            return FALSE;
        query->State.InitiatingProcessor = NULL;
        query->State.InitiatingState = 1u;
        query->State.Latency = 44000u;
        query->State.BreakEvenDuration = 101500u;
        query->State.DependencyArrayUsed = 8u;
        PEP_PROCESSOR_IDLE_DEPENDENCY *deps = query->State.DependencyArray;
        for (i = 0; i < 8u; i++) {
            deps[i].TargetProcessor = Sm.Core[i].KernelHandle;
            deps[i].ExpectedState = 1u;
            deps[i].AllowDeeperStates = TRUE;
            deps[i].LooseDependency = TRUE;
        }
        Sm.PlatformIdleMode = 1u;
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_COORDINATED_STATE_NAME) {
        static const WCHAR plat_name[] = L"S0ix_APSS_PC";
        PPEP_PPM_QUERY_STATE_NAME query = data;
        if (!query || Sm.PlatformStateCount == 0u || query->StateIndex != 0u)
            return FALSE;
        return SmFillStateName(query, plat_name, (USHORT)RTL_NUMBER_OF(plat_name));
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATE_RESIDENCIES) {
        PPEP_PPM_PLATFORM_STATE_RESIDENCIES res = data;
        if (!res || Sm.PlatformStateCount == 0u || res->Count < 1u || !res->States)
            return FALSE;
        InterlockedIncrement(&Sm.ResidencyQueries);
        res->States[0].Residency = (ULONG64)InterlockedCompareExchange64(&Sm.PlatformIdleResidency100ns, 0, 0);
        res->States[0].TransitionCount = (ULONG64)InterlockedCompareExchange64(&Sm.PlatformIdleTransitions, 0, 0);
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_ENUMERATE_BOOT_VETOES) {
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_VETO_REASONS) {
        if (!data)
            return FALSE;
        ((PPEP_PPM_QUERY_VETO_REASONS)data)->VetoReasonCount = 3;
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_VETO_REASON) {
        static const WCHAR reason_ret[] = L"RetentionDisabled";
        static const WCHAR reason_cl5[] = L"ClusterIdleDisabled";
        static const WCHAR reason_plat[] = L"PlatformIdleDisabled";
        PPEP_PPM_QUERY_VETO_REASON query = data;
        const WCHAR *src;
        USHORT len;
        if (!query || query->VetoReason < 1 || query->VetoReason > 3)
            return FALSE;
        if (query->VetoReason == 1) {
            src = reason_ret;
            len = sizeof(reason_ret);
        } else if (query->VetoReason == 2) {
            src = reason_cl5;
            len = sizeof(reason_cl5);
        } else {
            src = reason_plat;
            len = sizeof(reason_plat);
        }
        if (!query->Name) {
            query->NameSize = len;
            return TRUE;
        }
        if (query->NameSize < len)
            return FALSE;
        RtlCopyMemory(query->Name, src, len);
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_PERF_CHECK_COMPLETE) {
        if (KeQueryInterruptTime() - Sm.LastSample >= SmPollInterval100ns())
            SmWake();
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_DOMAIN_INFO) {
        PPEP_PPM_QUERY_DOMAIN_INFO information = data;
        if (!information || information->DomainId >= 2)
            return FALSE;
        information->CoordinationType = PROCESSOR_DOMAIN_COORDINATION_SW_ANY;
        information->IdleProcessorsDiscounted = TRUE;
        information->SchedulerDirectedTransitionsSupported = FALSE;
        information->AffinitizePerfSet = FALSE;
        /* Units are 100 ns: match the 20 ms passive worker interval, 1 ms overhead. */
        information->WorstCaseTransitionLatency = 200000;
        information->WorstCaseTransitionOverhead = 10000;
        return TRUE;
    }
    if (!core)
        return FALSE;
    domain = SmDomain(core->Number);
    switch (notification) {
    case PEP_NOTIFY_PPM_QUERY_CAPABILITIES: {
        PPEP_PPM_QUERY_CAPABILITIES capabilities = data;
        RtlZeroMemory(capabilities, sizeof(*capabilities));
        capabilities->FeedbackCounterCount = 2;
        capabilities->IdleStateCount = 3;
        capabilities->PerformanceStatesSupported = TRUE;
        capabilities->DiscretePerformanceStateCount = SM_LEVEL_COUNT;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_FEEDBACK_COUNTERS: {
        PPEP_PPM_QUERY_FEEDBACK_COUNTERS counters = data;
        ULONG peak_khz = SmFrequencyKhz[domain][SM_LEVEL_COUNT - 1];
        if (counters->Count != 2)
            return FALSE;
        RtlZeroMemory(counters->Counters, 2 * sizeof(counters->Counters[0]));
        for (i = 0; i < 2; i++) {
            counters->Counters[i].Type = PROCESSOR_FEEDBACK_TYPE_INSTANTANEOUS;
            counters->Counters[i].Counter = i;
            counters->Counters[i].NominalRate = i ? peak_khz : (peak_khz + 500) / 1000;
        }
        return TRUE;
    }
    case PEP_NOTIFY_PPM_FEEDBACK_READ: {
        PPEP_PPM_FEEDBACK_READ read = data;
        ULONG khz = (ULONG)InterlockedCompareExchange((volatile LONG *)&Sm.ObservedKhz[domain], 0, 0);
        ULONGLONG max_age = (Sm.Applied[domain] == 0)
                                ? (InterlockedCompareExchange(&Sm.DisplayOn, 0, 0) ? 15000000ULL : 30000000ULL)
                                : 5000000ULL;
        if (read->CounterIndex >= 2 || !khz || !Sm.LastObservation ||
            KeQueryInterruptTime() - Sm.LastObservation > max_age)
            return FALSE;
        /* Report the firmware's current level, including firmware-side limits. */
        read->InstantaneousValue = read->CounterIndex ? khz : (khz + 500) / 1000;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_PERF_CAPABILITIES: {
        PPEP_PPM_QUERY_PERF_CAPABILITIES capabilities = data;
        ULONG peak_khz = SmFrequencyKhz[domain][SM_LEVEL_COUNT - 1];
        capabilities->HighestPerformance = peak_khz;
        capabilities->NominalPerformance = peak_khz;
        capabilities->LowestNonlinearPerformance = SmFrequencyKhz[domain][0];
        capabilities->LowestPerformance = capabilities->LowestNonlinearPerformance;
        capabilities->DomainId = domain;
        capabilities->DomainMembers = domain ? 2 : 6;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_DISCRETE_PERF_STATES: {
        PPEP_PPM_QUERY_DISCRETE_PERF_STATES states = data;
        if (states->Count != SM_LEVEL_COUNT || !states->States)
            return FALSE;
        RtlZeroMemory(states->States, states->Count * sizeof(states->States[0]));
        for (i = 0; i < states->Count; i++) {
            index = SmLevelFromState(i);
            states->States[i].Performance = SmFrequencyKhz[domain][index];
            states->States[i].Frequency = (SmFrequencyKhz[domain][index] + 500) / 1000;
        }
        return TRUE;
    }
    case PEP_NOTIFY_PPM_PERF_CONSTRAINTS: {
        PPEP_PPM_PERF_CONSTRAINTS constraints = data;
        constraints->GuaranteedPerformanceLimit =
            min(Sm.NominalKhz[domain], SmFrequencyKhz[domain][SmEffectiveCeiling(domain)]);
        constraints->LimitReasons = Sm.Fault                 ? PERFORMANCE_LIMIT_POWER
                                    : Sm.CoolingBand[domain] ? PERFORMANCE_LIMIT_THERMAL
                                                             : 0;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_PERF_SET: {
        PPEP_PPM_PERF_SET request = data;
        ULONG ceiling = SmChooseLevel(domain, request->MaximumPerformance, request->MaximumPerformance);
        index = SmChooseLevel(domain, request->DesiredPerformance, request->MaximumPerformance);
        SmRequestPerf(domain, index, ceiling);
        return TRUE;
    }
    case PEP_NOTIFY_PPM_PERF_SET_STATE: {
        PPEP_PPM_PERF_SET_STATE request = data;
        if (request->DesiredPerformanceState == PEP_SET_STATE_AUTONOMOUS_MODE)
            return FALSE;
        index = SmChooseState(request->DesiredPerformanceState, request->MinimumPerformanceState,
                              request->MaximumPerformanceState);
        if (index == MAXULONG)
            return FALSE;
        SmRequestPerf(domain, index, SmLevelFromState(request->MaximumPerformanceState));
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_PERF_EPP_SUPPORT:
        ((PPEP_PPM_QUERY_PERF_EPP_SUPPORT)data)->EnergyPerformancePreferenceSupported = FALSE;
        return TRUE;
    case PEP_NOTIFY_PPM_QUERY_AUTONOMOUS_SUPPORT:
        ((PPEP_PPM_QUERY_PERF_AUTONOMOUS_SUPPORT)data)->AutonomousCapability =
            PROCESSOR_AUTONOMOUS_CAPABILITY_UNSUPPORTED;
        return TRUE;
    case PEP_NOTIFY_PPM_QUERY_IDLE_STATES_V2: {
        PPEP_PPM_QUERY_IDLE_STATES_V2 states = data;
        PEP_PROCESSOR_IDLE_STATE_V2 *idle;
        if (states->Count != 3)
            return FALSE;
        idle = states->IdleStates;
        RtlZeroMemory(idle, 3 * sizeof(*idle));
        for (i = 0; i < 3; i++) {
            idle[i].Interruptible = TRUE;
            idle[i].CacheCoherent = TRUE;
            idle[i].ThreadContextRetained = TRUE;
            idle[i].WakesSpuriously = TRUE;
        }
        idle[0].Latency = 10;
        idle[0].BreakEvenDuration = 10;
        /* Live dada DTB /cpus/idle-states: medium-cluster0-c4 (exit 129 us, min 560 us)
         * and large-cluster1-c4 (exit 130 us, min 686 us), arm,psci-suspend-param = 0x4. */
        idle[1].Latency = domain ? 1300 : 1290;
        idle[1].BreakEvenDuration = domain ? 6860 : 5600;
        /* Live dada DTB domain-idle-state: {medium,large}-cluster-cl5
         * (exit-latency-us = 1983 -> 19830 in 100 ns, min-residency-us = 9144),
         * arm,psci-suspend-param = 0x01000054. */
        idle[2].Latency = Sm.ClusterIdleLatency ? Sm.ClusterIdleLatency : 19830u;
        idle[2].BreakEvenDuration = 91440;
        return TRUE;
    }
    case PEP_NOTIFY_PPM_QUERY_PROCESSOR_STATE_NAME: {
        static const WCHAR s0[] = L"WFI";
        static const WCHAR s1[] = L"C4_Ret";
        static const WCHAR s2[] = L"CL5_PllOff";
        PPEP_PPM_QUERY_STATE_NAME query = data;
        if (!query || query->StateIndex >= 3u)
            return FALSE;
        if (query->StateIndex == 0u)
            return SmFillStateName(query, s0, (USHORT)RTL_NUMBER_OF(s0));
        if (query->StateIndex == 1u)
            return SmFillStateName(query, s1, (USHORT)RTL_NUMBER_OF(s1));
        return SmFillStateName(query, s2, (USHORT)RTL_NUMBER_OF(s2));
    }
    case PEP_NOTIFY_PPM_TEST_IDLE_STATE: {
        PPEP_PPM_TEST_IDLE_STATE state = data;
        BOOLEAN is_plat = (state->PlatformState != PEP_PLATFORM_IDLE_STATE_NONE);
        if (state->ProcessorState >= 3u ||
            (is_plat && (Sm.PlatformStateCount == 0u || state->PlatformState != 0u))) {
            state->VetoReason = 1;
        } else if (is_plat) {
            InterlockedIncrement(&Sm.PlatformIdleTests);
            if (!InterlockedCompareExchange(&Sm.Retention, 0, 0)) {
                state->VetoReason = 1;
            } else if (!InterlockedCompareExchange(&Sm.PlatformIdleEnabled, 0, 0) ||
                       state->ProcessorState == 0u) {
                state->VetoReason = 3;
            } else if (state->ProcessorState == 2u) {
                LONG mask = InterlockedCompareExchange(&Sm.ClusterIdleMask, 0, 0);
                InterlockedIncrement(&Sm.ClusterIdleTests[domain]);
                state->VetoReason = ((mask & (1L << domain)) != 0) ? 0 : 2;
            } else {
                state->VetoReason = 0;
            }
        } else if (state->ProcessorState == 0u) {
            state->VetoReason = 0;
        } else if (state->ProcessorState == 1u) {
            state->VetoReason = InterlockedCompareExchange(&Sm.Retention, 0, 0) ? 0 : 1;
        } else {
            LONG mask = InterlockedCompareExchange(&Sm.ClusterIdleMask, 0, 0);
            InterlockedIncrement(&Sm.ClusterIdleTests[domain]);
            state->VetoReason =
                (InterlockedCompareExchange(&Sm.Retention, 0, 0) && ((mask & (1L << domain)) != 0)) ? 0 : 2;
        }
        return TRUE;
    }
    case PEP_NOTIFY_PPM_IDLE_COMPLETE: {
        PPEP_PPM_IDLE_COMPLETE complete = data;
        if (complete && complete->PlatformState == 0u)
            InterlockedIncrement(&Sm.PlatformIdleComplete);
        return TRUE;
    }
    case PEP_NOTIFY_PPM_IDLE_PRE_EXECUTE:
    case PEP_NOTIFY_PPM_IDLE_EXECUTE: {
        PPEP_PPM_IDLE_EXECUTE state = data;
        BOOLEAN is_plat = (state->PlatformState == 0u && Sm.PlatformStateCount != 0u);
        if (state->ProcessorState >= 3u ||
            (state->PlatformState != PEP_PLATFORM_IDLE_STATE_NONE && !is_plat) ||
            KeGetCurrentProcessorNumber() != core->Number) {
            state->Status = STATUS_INVALID_PARAMETER;
            return TRUE;
        }
        state->Status = STATUS_SUCCESS;
        if (notification == PEP_NOTIFY_PPM_IDLE_PRE_EXECUTE) {
            if (is_plat)
                InterlockedIncrement(&Sm.PlatformIdlePreExec);
            return TRUE;
        }
        ULONGLONG plat_t0 = is_plat ? _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 2)) : 0ULL;
        __dsb(_ARM64_BARRIER_SY);
        if (!state->ProcessorState || !InterlockedCompareExchange(&Sm.Retention, 0, 0)) {
            SmClearGicrWaker(core->Number);
            __wfi();
        } else {
            ULONGLONG next_wake = MAXULONGLONG;
            ULONGLONG vctl = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 3, 1)); /* CNTV_CTL_EL0 */
            ULONGLONG pctl = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 2, 1)); /* CNTP_CTL_EL0 */
            if ((vctl & 3ULL) == 1ULL) {
                ULONGLONG vcval = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 3, 2)); /* CNTV_CVAL_EL0 */
                ULONGLONG vct = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 2));   /* CNTVCT_EL0 */
                ULONGLONG pct = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 1));   /* CNTPCT_EL0 */
                ULONGLONG p_wake = (vcval > vct) ? (pct + (vcval - vct)) : pct;
                if (p_wake < next_wake)
                    next_wake = p_wake;
            }
            if ((pctl & 3ULL) == 1ULL) {
                ULONGLONG pcval = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 2, 2)); /* CNTP_CVAL_EL0 */
                if (pcval < next_wake)
                    next_wake = pcval;
            }
            Sm.CoreWakeupCycles[core->Number] = next_wake;
            LONG all_bit = 1L << core->Number;
            LONG prev_all = InterlockedOr(&Sm.AllCoresIdleMask, all_bit);
            BOOLEAN slept_ss3 = FALSE;
            if (is_plat && InterlockedCompareExchange(&Sm.AppsPcEnabled, 0, 0) &&
                ((prev_all | all_bit) == 0xFFL)) {
                if (SmDdrPrepareAppsPcAtomic()) {
                    InterlockedIncrement(&Sm.AppsPcAttempts);
                    LONG rc = SmPsciSleepChecked(core->Number, SM_PSCI_SS3_STATE, 2u);
                    SmDdrRestoreQupAtomic();
                    if (rc >= 0) {
                        slept_ss3 = TRUE;
                    } else if (rc == -3) {
                        InterlockedIncrement(&Sm.AppsPcDenied);
                    } else {
                        InterlockedExchange(&Sm.AppsPcLastErr, rc);
                        InterlockedIncrement(&Sm.AppsPcRejects);
                        InterlockedExchange(&Sm.AppsPcEnabled, 0);
                    }
                }
            }
            if (!slept_ss3) {
                if ((state->ProcessorState == 2u || is_plat) &&
                    ((InterlockedCompareExchange(&Sm.ClusterIdleMask, 0, 0) & (1L << domain)) != 0)) {
                    /* QTEE on SM8750 operates in PSCI OSI mode: earlier cores in a cluster enter C4
                     * (0x00000004) and ONLY the last core completing the cluster mask requests CL5
                     * (0x01000054). A transient PSCI_RET_DENIED (-3) race falls back to C4 without
                     * disabling CL5; any other negative PSCI error auto-disables that domain. */
                    ULONGLONG now = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 2));
                    if (SmCoreInBounceCooldown(core->Number, now)) {
                        InterlockedIncrement(&Sm.PsciBounceSkipped[core->Number]);
                        __wfi();
                    } else {
                        LONG local_bit = 1L << (domain ? (core->Number - 6u) : core->Number);
                        LONG full_mask = domain ? 0x03L : 0x3FL;
                        LONG prev = InterlockedOr(&Sm.ClusterCl5Cores[domain], local_bit);
                        if ((prev | local_bit) == full_mask) {
                            LONG rc = SmPsciSleepChecked(core->Number, SM_PSCI_CL5_STATE, 1u);
                            if (rc >= 0) {
                                /* Slept in CL5 (rc==0) or bounced->WFI (rc==1). */
                            } else if (rc == -3) {
                                InterlockedIncrement(&Sm.ClusterIdleDenied);
                                if (SmPsciSleepChecked(core->Number, SM_PSCI_C4_STATE, 0u) < 0)
                                    __wfi();
                            } else {
                                InterlockedExchange(&Sm.ClusterIdleLastErr, rc);
                                InterlockedIncrement(&Sm.ClusterIdleRejects);
                                InterlockedAnd(&Sm.ClusterIdleMask, ~(1L << domain));
                                if (SmPsciSleepChecked(core->Number, SM_PSCI_C4_STATE, 0u) < 0)
                                    __wfi();
                            }
                        } else {
                            if (SmPsciSleepChecked(core->Number, SM_PSCI_C4_STATE, 0u) < 0)
                                __wfi();
                        }
                        InterlockedAnd(&Sm.ClusterCl5Cores[domain], ~local_bit);
                    }
                } else if (SmPsciSleepChecked(core->Number, SM_PSCI_C4_STATE, 0u) < 0) {
                    InterlockedIncrement(&Sm.RetentionRejects);
                    InterlockedExchange(&Sm.Retention, 0);
                    __wfi();
                }
            }
            InterlockedAnd(&Sm.AllCoresIdleMask, ~all_bit);
            SmDdrRestoreQupAtomic();
            Sm.CoreWakeupCycles[core->Number] = MAXULONGLONG;
        }
        if (is_plat) {
            ULONGLONG plat_t1 = _ReadStatusReg(ARM64_SYSREG(3, 3, 14, 0, 2));
            ULONGLONG dt = (plat_t1 >= plat_t0) ? (plat_t1 - plat_t0) : 0ULL;
            /* 19.2 MHz ticks -> 100 ns units: ticks * 25 / 48 (exact). */
            ULONGLONG dur_100ns = (dt * 25ULL + 24ULL) / 48ULL;
            InterlockedExchangeAdd64(&Sm.PlatformIdleResidency100ns, (LONG64)dur_100ns);
            InterlockedIncrement64(&Sm.PlatformIdleTransitions);
        }
        return TRUE;
    }
    default:
        return FALSE;
    }
}
