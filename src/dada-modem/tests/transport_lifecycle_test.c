/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "../transport.c"

BOOLEAN DadaMpssIsBooted(VOID) { return FALSE; }
BOOLEAN DadaMpssIsDsmAssigned(VOID) { return FALSE; }
static volatile LONG snapshot_pause, snapshot_entered;
VOID DadaMpssGetRmtfsInfo(DADA_MODEM_RMTFS_INFO *info) {
    InterlockedIncrement(&snapshot_entered);
    while(snapshot_pause) Sleep(1);
    memset(info,0,sizeof(*info));
}
VOID DadaIpaWake(VOID) { }

static DWORD WINAPI start_transport(PVOID ptr) {
    NTSTATUS *status=ptr; *status=DadaModemTransportStart(); return 0;
}
static DWORD WINAPI stop_transport(PVOID ptr) {
    (void)ptr; DadaModemTransportStop(); return 0;
}
static DWORD WINAPI send_transport(PVOID ptr) {
    const UCHAR packet[32]={0};
    *(NTSTATUS *)ptr=DadaModemQrtrSend(packet,sizeof(packet)); return 0;
}
static DWORD WINAPI snapshot_transport(PVOID ptr) {
    DadaModemFillSnapshot((DADA_MODEM_SNAPSHOT *)ptr); return 0;
}
static DWORD WINAPI receive_transport(PVOID ptr) {
    ULONG mode=(ULONG)(uintptr_t)ptr;
    if(mode==2) { DADA_MODEM_AT_RX_REP rep; (void)DadaModemAtRecv(5000,&rep); }
    else { DADA_MODEM_QRTR_RX_REP rep; (void)DadaModemQrtrRecv(5000,mode ? QRTR_PORT_QMI_CLIENT : 0,&rep); }
    return 0;
}
static void join(HANDLE h) { assert(WaitForSingleObject(h,3000)==WAIT_OBJECT_0); CloseHandle(h); }
static void wait_value(volatile LONG *p, LONG expected) {
    DWORD start=GetTickCount();
    while(*p<expected) { assert(GetTickCount()-start<3000); Sleep(1); }
}
static void assert_stopped(void) {
    assert(gTransportState==TransportStopped && gTransportUsers==0);
    assert(test_allocations==0 && test_mappings==0 && test_threads==0);
    assert(!gModem.Thread && !gModem.Initialized);
}
static void test_parallel_start(void) {
    NTSTATUS a=-1,b=-1;
    DadaModemTransportResume(); test_pause_alloc=1; test_alloc_entered=0;
    LONG before=test_thread_creates;
    HANDLE first=CreateThread(NULL,0,start_transport,&a,0,NULL);
    wait_value(&test_alloc_entered,1);
    HANDLE second=CreateThread(NULL,0,start_transport,&b,0,NULL);
    Sleep(10); assert(!gModem.Initialized && test_thread_creates==before);
    test_pause_alloc=0; join(first); join(second);
    assert(NT_SUCCESS(a) && NT_SUCCESS(b)); assert(test_thread_creates==before+1);
    assert(gModem.Initialized && test_allocations==5 && test_mappings==3);
    DadaModemTransportStop(); assert_stopped();
}
static void test_start_stop_overlap(void) {
    NTSTATUS status=-1;
    DadaModemTransportResume(); test_pause_alloc=1; test_alloc_entered=0;
    HANDLE starter=CreateThread(NULL,0,start_transport,&status,0,NULL);
    wait_value(&test_alloc_entered,1);
    HANDLE stopper=CreateThread(NULL,0,stop_transport,NULL,0,NULL);
    Sleep(10); test_pause_alloc=0; join(starter); join(stopper);
    assert(NT_SUCCESS(status)); assert_stopped();
    assert(DadaModemTransportStart()==STATUS_DEVICE_NOT_READY);
}
static void test_failure_retry(void) {
    for(int failure=1;failure<=10;failure++) {
        DadaModemTransportResume(); test_alloc_calls=0; test_map_calls=0;
        test_fail_alloc=failure<=5 ? failure : 0;
        test_fail_map=failure>=6 && failure<=8 ? failure-5 : 0;
        test_fail_thread=failure==9; test_fail_reference=failure==10;
        assert(!NT_SUCCESS(DadaModemTransportStart())); assert_stopped();
        test_fail_alloc=test_fail_map=test_fail_thread=test_fail_reference=0;
        assert(NT_SUCCESS(DadaModemTransportStart()));
        DadaModemTransportStop(); assert_stopped();
    }
}
static void test_receive_data(void) {
    DadaModemTransportResume(); assert(NT_SUCCESS(DadaModemTransportStart()));
    const UCHAR at[]={ 'O','K' };
    EnqueueAtRx(at,sizeof(at));
    DADA_MODEM_AT_RX_REP rep;
    assert(DadaModemAtRecv(50,&rep)==STATUS_SUCCESS);
    assert(rep.Bytes==sizeof(at) && memcmp(rep.Data,at,sizeof(at))==0);
    assert(DadaModemAtRecv(1,&rep)==STATUS_TIMEOUT);
    UCHAR packet[32]={0};
    *(ULONG *)(packet+0)=QRTR_PROTO_VER_1;
    *(ULONG *)(packet+4)=QRTR_TYPE_DATA;
    *(ULONG *)(packet+28)=QRTR_PORT_QMI_CLIENT;
    InspectAndEnqueueQrtr(packet,sizeof(packet));
    DADA_MODEM_QRTR_RX_REP qrtr;
    assert(DadaModemQrtrRecv(50,QRTR_PORT_QMI_CLIENT,&qrtr)==STATUS_SUCCESS);
    assert(qrtr.Bytes==sizeof(packet) && memcmp(qrtr.Data,packet,sizeof(packet))==0);
    assert(DadaModemQrtrRecv(1,QRTR_PORT_QMI_CLIENT,&qrtr)==STATUS_TIMEOUT);
    DadaModemTransportStop(); assert_stopped();
}
static void test_send_stop(void) {
    DadaModemTransportResume(); assert(NT_SUCCESS(DadaModemTransportStart()));
    gModem.VersionReady=TRUE; gModem.Ipcrtr.Acked=TRUE; gModem.Ipcrtr.Rcid=1;
    test_pause_delay=1; test_delay_entered=0;
    NTSTATUS status=STATUS_SUCCESS;
    HANDLE sender=CreateThread(NULL,0,send_transport,&status,0,NULL);
    wait_value(&test_delay_entered,1);
    HANDLE stopper=CreateThread(NULL,0,stop_transport,NULL,0,NULL);
    assert(WaitForSingleObject(stopper,20)==WAIT_TIMEOUT);
    assert(test_allocations==5 && test_mappings==3);
    test_pause_delay=0; join(sender); join(stopper);
    assert(status==STATUS_DEVICE_NOT_READY); assert_stopped();
}
static void test_drain_and_blocked_receivers(void) {
    DadaModemTransportResume(); assert(NT_SUCCESS(DadaModemTransportStart()));
    HANDLE receivers[9];
    for(ULONG i=0;i<9;i++) receivers[i]=CreateThread(NULL,0,receive_transport,(PVOID)(uintptr_t)(i%3),0,NULL);
    wait_value(&test_waiters,9);
    /* Stop must retain mappings and locks while a real snapshot is in flight. */
    DADA_MODEM_SNAPSHOT inflight;
    snapshot_pause=1; snapshot_entered=0;
    HANDLE snapshotter=CreateThread(NULL,0,snapshot_transport,&inflight,0,NULL);
    wait_value(&snapshot_entered,1);
    HANDLE stopper=CreateThread(NULL,0,stop_transport,NULL,0,NULL);
    for(ULONG i=0;i<9;i++) join(receivers[i]);
    assert(WaitForSingleObject(stopper,20)==WAIT_TIMEOUT);
    assert(test_allocations==5 && test_mappings==3);
    assert(!TransportAcquire());
    DADA_MODEM_SNAPSHOT snap; DadaModemFillSnapshot(&snap);
    assert(snap.LinkStatus==STATUS_DEVICE_NOT_READY);
    snapshot_pause=0; join(snapshotter); join(stopper); assert_stopped();
    DadaModemTransportStop(); assert_stopped();
}
int main(void) {
    DadaModemTransportInitialize();
    assert(DadaModemTransportStart()==STATUS_DEVICE_NOT_READY);
    test_parallel_start(); test_start_stop_overlap(); test_failure_retry(); test_receive_data(); test_send_stop(); test_drain_and_blocked_receivers();
    assert(test_max_threads<=1);
    for(ULONG i=0;i<test_event_count;i++) assert(CloseHandle(test_events[i]));
    puts("modem transport lifecycle tests passed (parallel start, stop overlap, failures/retry, user drain, all receiver wakeups)");
    return 0;
}
