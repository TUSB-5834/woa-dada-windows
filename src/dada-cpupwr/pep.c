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
        if (item)
            InterlockedAnd(&Sm.RegisteredMask, ~(1 << item->Number));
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

BOOLEAN SmProcessorNotification(PEPHANDLE handle, ULONG notification, PVOID data) {
    SM_CORE *core = CoreHandle(handle);
    ULONG domain, index, i;
    /* Platform queries are not addressed to an individual processor. */
    if (notification == PEP_NOTIFY_PPM_QUERY_PLATFORM_STATES) {
        if (!data)
            return FALSE;
        ((PPEP_PPM_QUERY_PLATFORM_STATES)data)->PlatformStateCount = 0;
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_VETO_REASONS) {
        if (!data)
            return FALSE;
        ((PPEP_PPM_QUERY_VETO_REASONS)data)->VetoReasonCount = 2;
        return TRUE;
    }
    if (notification == PEP_NOTIFY_PPM_QUERY_VETO_REASON) {
        static const WCHAR reason_ret[] = L"RetentionDisabled";
        static const WCHAR reason_cl5[] = L"ClusterIdleDisabled";
        PPEP_PPM_QUERY_VETO_REASON query = data;
        const WCHAR *src;
        USHORT len;
        if (!query || (query->VetoReason != 1 && query->VetoReason != 2))
            return FALSE;
        src = (query->VetoReason == 1) ? reason_ret : reason_cl5;
        len = (query->VetoReason == 1) ? sizeof(reason_ret) : sizeof(reason_cl5);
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
    case PEP_NOTIFY_PPM_TEST_IDLE_STATE: {
        PPEP_PPM_TEST_IDLE_STATE state = data;
        if (state->PlatformState != PEP_PLATFORM_IDLE_STATE_NONE || state->ProcessorState >= 3) {
            state->VetoReason = 1;
        } else if (state->ProcessorState == 0) {
            state->VetoReason = 0;
        } else if (state->ProcessorState == 1) {
            state->VetoReason = InterlockedCompareExchange(&Sm.Retention, 0, 0) ? 0 : 1;
        } else {
            LONG mask = InterlockedCompareExchange(&Sm.ClusterIdleMask, 0, 0);
            InterlockedIncrement(&Sm.ClusterIdleTests[domain]);
            state->VetoReason =
                (InterlockedCompareExchange(&Sm.Retention, 0, 0) && ((mask & (1L << domain)) != 0)) ? 0 : 2;
        }
        return TRUE;
    }
    case PEP_NOTIFY_PPM_IDLE_COMPLETE:
        return TRUE;
    case PEP_NOTIFY_PPM_IDLE_PRE_EXECUTE:
    case PEP_NOTIFY_PPM_IDLE_EXECUTE: {
        PPEP_PPM_IDLE_EXECUTE state = data;
        if (state->ProcessorState >= 3 || state->PlatformState != PEP_PLATFORM_IDLE_STATE_NONE ||
            KeGetCurrentProcessorNumber() != core->Number) {
            state->Status = STATUS_INVALID_PARAMETER;
            return TRUE;
        }
        state->Status = STATUS_SUCCESS;
        if (notification == PEP_NOTIFY_PPM_IDLE_EXECUTE) {
            __dsb(_ARM64_BARRIER_SY);
            if (!state->ProcessorState || !InterlockedCompareExchange(&Sm.Retention, 0, 0)) {
                __wfi();
            } else if (state->ProcessorState == 2 &&
                       ((InterlockedCompareExchange(&Sm.ClusterIdleMask, 0, 0) & (1L << domain)) != 0)) {
                /* QTEE on SM8750 operates in PSCI OSI mode: earlier cores in a cluster enter C4
                 * (0x00000004) and ONLY the last core completing the cluster mask requests CL5
                 * (0x01000054). A transient PSCI_RET_DENIED (-3) race falls back to C4 without
                 * disabling CL5; any other negative PSCI error auto-disables that domain. */
                LONG local_bit = 1L << (domain ? (core->Number - 6u) : core->Number);
                LONG full_mask = domain ? 0x03L : 0x3FL;
                LONG prev = InterlockedOr(&Sm.ClusterCl5Cores[domain], local_bit);
                if ((prev | local_bit) == full_mask) {
                    LONG rc = SmPsci(SM_CPU_SUSPEND, SM_PSCI_CL5_STATE);
                    if (rc == 0) {
                        InterlockedIncrement(&Sm.ClusterIdleEntries[domain]);
                    } else if (rc == -3) {
                        InterlockedIncrement(&Sm.ClusterIdleDenied);
                        if (SmPsci(SM_CPU_SUSPEND, SM_PSCI_C4_STATE) < 0)
                            __wfi();
                        else
                            InterlockedIncrement(&Sm.RetentionEntries);
                    } else {
                        InterlockedExchange(&Sm.ClusterIdleLastErr, rc);
                        InterlockedIncrement(&Sm.ClusterIdleRejects);
                        InterlockedAnd(&Sm.ClusterIdleMask, ~(1L << domain));
                        if (SmPsci(SM_CPU_SUSPEND, SM_PSCI_C4_STATE) < 0)
                            __wfi();
                        else
                            InterlockedIncrement(&Sm.RetentionEntries);
                    }
                } else {
                    if (SmPsci(SM_CPU_SUSPEND, SM_PSCI_C4_STATE) < 0)
                        __wfi();
                    else
                        InterlockedIncrement(&Sm.RetentionEntries);
                }
                InterlockedAnd(&Sm.ClusterCl5Cores[domain], ~local_bit);
            } else if (SmPsci(SM_CPU_SUSPEND, SM_PSCI_C4_STATE) < 0) {
                InterlockedIncrement(&Sm.RetentionRejects);
                InterlockedExchange(&Sm.Retention, 0);
                __wfi();
            } else {
                InterlockedIncrement(&Sm.RetentionEntries);
            }
        }
        return TRUE;
    }
    default:
        return FALSE;
    }
}
