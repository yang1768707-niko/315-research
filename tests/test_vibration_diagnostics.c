
#include "comm_protocol.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
typedef enum { HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT } HAL_StatusTypeDef;
static struct { uint32_t CTRL,CYCCNT; } fake_dwt;
static struct { uint32_t DEMCR; } fake_debug;
#define DWT (&fake_dwt)
#define CoreDebug (&fake_debug)
#define CoreDebug_DEMCR_TRCENA_Msk 1U
#define DWT_CTRL_NOCYCCNT_Msk 2U
#define DWT_CTRL_CYCCNTENA_Msk 1U
#define VIBROMETER_FIFO_OVERRUN_FLAG 0x40U
#define VIBROMETER_FIFO_DMA_MAX_BYTES 1120U
#define DT_VIB_FIFO_WORD_SIZE 7U
#define CFG_TASK_DT_SEND_ID 0U
#define CFG_SCH_PRIO_1 0U
#define DT_BLE_BUSY_RETRY_PERIOD_MS 2U
static uint32_t SystemCoreClock=1000000U,now_ms;
static struct {
  uint8_t VibStreaming,VibPacketPending,SensorSendPending,SensorSeq,VibSeq,SensorAudioReportedMask;
  uint16_t VibPendingLength;
} Custom_App_Context;
static CommLink CommStreamLink=COMM_LINK_BLE;
static uint16_t CommBleCapacity=244U,CommActiveFactor=4U,CommPhase,CommFrameLength,CommStatusMask;
static uint16_t CommStatusByCode[5];
static uint32_t CommRawIndex,CommBatchId=123U,CommRetryAt;
static uint8_t CommBatchPending,CommFinalPending,CommDraining,CommDrainStatus,CommFrameCode;
static uint16_t CommTimedMask;
static CommScalars CommFinalScalars;
static uint8_t CommFrame[COMM_FRAME_MAX],VibFifoRawBuffer[VIBROMETER_FIFO_DMA_MAX_BYTES];
static int16_t CommSamples[40][3];
static uint16_t fifo_words;
static uint8_t fifo_flags;
static unsigned reads,stops,logs,submits;
static HAL_StatusTypeDef status_result=HAL_OK,data_result=HAL_OK;
static CommResult send_result=COMM_OK;
static uint8_t last_frame[COMM_FRAME_MAX];
static uint16_t last_length;
static char report[4096];
static uint32_t HAL_GetTick(void){return now_ms;}
static void DT_Log(const char *line){
  assert(!Custom_App_Context.VibStreaming);
  assert(strlen(report)+strlen(line)<sizeof(report));
  strcat(report,line);logs++;
}
static void UTIL_SEQ_SetTask(uint32_t task,uint32_t priority){(void)task;(void)priority;}
static void DT_UpdateLowPowerLock(void){}
static void DT_UpdateStatusLeds(void){}
static uint8_t VibFifoIrqPending;
static uint8_t Vibrometer_IsReady(void){return 1U;}
static HAL_StatusTypeDef Vibrometer_Stop(void){stops++;fifo_words=0;fifo_flags=0;return HAL_OK;}
static HAL_StatusTypeDef Vibrometer_ReadFifoStatus(uint16_t *words,uint8_t *flags){
  DWT->CYCCNT+=120U;
  *words=fifo_words;*flags=fifo_flags;return status_result;
}
static HAL_StatusTypeDef Vibrometer_ReadFifoData(uint8_t *dst,uint16_t bytes){
  DWT->CYCCNT+=200U;reads++;
  for(unsigned n=0;n<bytes/7U;n++){
    dst[n*7U]=0;
    for(unsigned a=0;a<3;a++)Comm_WriteU16(dst+n*7U+1U+2U*a,(uint16_t)(CommRawIndex+n+a));
  }
  if(data_result==HAL_OK)fifo_words-=bytes/7U;
  return data_result;
}
static uint16_t dma_bytes;
static void Vibrometer_AbortFifoRead(void){dma_bytes=0U;}
static HAL_StatusTypeDef Vibrometer_StopSamplingKeepFifo(void){return HAL_OK;}
static HAL_StatusTypeDef Vibrometer_ReadFifoDataAsync(uint8_t *dst,uint16_t bytes){
  if (!dma_bytes) {dma_bytes=bytes;return HAL_BUSY;}
  assert(dma_bytes==bytes);
  dma_bytes=0U;
  return Vibrometer_ReadFifoData(dst,bytes);
}
static void DT_CommCollectScalars(CommScalars *values){memset(values,0,sizeof(*values));}
static void DT_CommStop(uint16_t mask){(void)mask;}
static CommResult transport(const CommSource *source,const uint8_t *bytes,uint16_t length){
  (void)source;DWT->CYCCNT+=800U;submits++;
  memcpy(last_frame,bytes,length);last_length=length;return send_result;
}
static int16_t nor[4096][3];
static uint32_t nor_count, nor_visible;
static unsigned nor_aborts, nor_reads;
static uint8_t nor_flushed, nor_fail, nor_wait_flush, nor_page_busy;

static void ZigbeeVibrationStore_Abort(void){++nor_aborts;nor_count=nor_visible=0;
  nor_flushed=0;}
static HAL_StatusTypeDef ZigbeeVibrationStore_Service(uint8_t final)
{
  if (nor_fail) return HAL_ERROR;
  if (final && nor_wait_flush) return HAL_BUSY;
  return HAL_OK;
}
static uint16_t ZigbeeVibrationStore_AsyncCapacity(void){return 42U;}
static HAL_StatusTypeDef ZigbeeVibrationStore_AppendAsync(const int16_t xyz[][3], uint16_t count)
{
  assert(!nor_flushed && nor_count+count<=sizeof(nor)/sizeof(nor[0]));
  memcpy(nor+nor_count,xyz,count*6U);nor_count+=count;
  return HAL_OK;
}
static HAL_StatusTypeDef ZigbeeVibrationStore_BlePollPage(uint32_t *committed)
{
  if (nor_fail) return HAL_ERROR;
  if (!nor_page_busy) nor_visible=((nor_count*6U)/256U)*256U/6U;
  *committed=nor_visible;
  return nor_page_busy ? HAL_BUSY : HAL_OK;
}
static HAL_StatusTypeDef ZigbeeVibrationStore_BleFinish(void)
{
  nor_visible=nor_count;nor_flushed=1U;return HAL_OK;
}
static uint32_t ZigbeeVibrationStore_SampleCount(void){return nor_count;}
static HAL_StatusTypeDef ZigbeeVibrationStore_BleRead(uint32_t first,uint16_t points,uint8_t *data)
{
  assert(!nor_page_busy && first+points<=nor_visible);
  ++nor_reads;
  memcpy(data,nor+first,points*6U);
  return HAL_OK;
}

#include "vibration-under-test.inc"

static void begin(void){
  memset(&Custom_App_Context,0,sizeof(Custom_App_Context));
  memset(CommStatusByCode,0,sizeof(CommStatusByCode));
  CommRawIndex=CommPhase=CommFrameLength=CommStatusMask=0;
  CommBatchPending=CommFinalPending=CommDraining=0;CommTimedMask=COMM_SENSOR_VIBRATION;
  CommFrameCode=0;now_ms=100U;CommRetryAt=0;
  status_result=data_result=HAL_OK;send_result=COMM_OK;
  fifo_flags=0;fifo_words=160;reads=stops=logs=submits=0;report[0]=0;
  DWT->CTRL=0;DWT->CYCCNT=0xffffff00U;
  Custom_App_Context.VibStreaming=1;
  CommBleVibActive=1U;CommBleVibCount=CommBleVibHead=CommBleFifoPending=dma_bytes=0U;
  CommBleSourceDone=CommBleSamplingStopped=CommBleTxWaiting=0U;
  CommBleVibIndex=0U;
  CommBleNorPhase=DT_BLE_NOR_IDLE;CommBleNorTarget=CommBleNorPoints=0U;
  CommBleNorCommitted=CommBleNorOffset=CommBleNorPrefetched=0U;
  nor_count=nor_visible=nor_aborts=nor_reads=nor_flushed=nor_fail=nor_wait_flush=nor_page_busy=0U;
  DT_VibDiagBegin();
}

static void capture(uint16_t count)
{
  fifo_words=count;
  DT_BleVibDrain();
  assert(dma_bytes != 0);
  ++now_ms;
  DT_BleVibDrain();
  assert(!dma_bytes);
}
static void expect_wave(uint32_t first, uint16_t count)
{
  assert(Comm_ReadU32(last_frame+12)==first && Comm_ReadU16(last_frame+16)==count);
  for (uint16_t i=0;i<count;++i)
    for (unsigned axis=0;axis<3;++axis)
      assert(Comm_ReadU16(last_frame+18+6U*i+2U*axis)==
             (uint16_t)(first+(uint32_t)i*CommActiveFactor+axis));
}

int main(void)
{
  Comm_Init(NULL);Comm_SetSession(COMM_LINK_BLE,1U);Comm_RegisterTransport(COMM_LINK_BLE,transport);

  begin();
  CommBatchPending=1U;
  capture(129);
  assert(reads==1 && CommBleVibCount==33 && CommPhase==1 && logs==0);
  DT_CommSendTask();
  assert(!CommBatchPending && VibStreamDiag.packets==0);
  ++now_ms;DT_CommSendTask();
  assert(submits==1 && CommBleVibCount==33);
  capture(99);
  send_result=COMM_BUSY;DT_CommSendTask();
  assert(VibStreamDiag.busy==1 && CommFrameLength && CommBleVibCount==20);
  expect_wave(0,37);
  uint8_t pending[COMM_FRAME_MAX];
  memcpy(pending,CommFrame,CommFrameLength);
  unsigned pending_length=CommFrameLength;
  capture(160);
  assert(CommBleVibCount==60 && reads==3 && CommPhase==0);
  assert(!memcmp(pending,CommFrame,pending_length));
  DT_CommSendTask();assert(VibStreamDiag.retry_skip==1);
  ++now_ms;send_result=COMM_OK;DT_CommSendTask();
  assert(last_length==pending_length && !memcmp(pending,last_frame,last_length));
  assert(VibStreamDiag.packets==1 && VibStreamDiag.full_packets==1);
  DT_CommSendTask();expect_wave(148,37);
  assert(CommBleVibCount==23);
  CommDraining=1;CommDrainStatus=COMM_STATUS_STOPPED;
  VibStreamDiag.reason=DT_VIB_STOP_COMMAND;
  capture(7);assert(CommBleSourceDone && CommBleVibCount==25);
  DT_CommSendTask();expect_wave(296,25);
  DT_CommSendTask();
  assert(!Custom_App_Context.VibStreaming && stops==1 && VibStreamDiag.samples==99);
  assert(VibStreamDiag.raw_read==395 && VibStreamDiag.short_packets==1 && logs==0);
  assert(VibStreamDiag.read_cycles==800 && VibStreamDiag.submit_cycles==3200);
  DT_VibDiagReport();assert(logs==10 && strstr(report,"queue_peak=60"));
  DT_VibDiagReport();assert(logs==10);

  begin();CommBleVibHead=DT_BLE_VIB_QUEUE_POINTS-10U;
  capture(160);DT_CommSendTask();expect_wave(0,37);
  capture(160);DT_CommSendTask();expect_wave(148,37);

  begin();fifo_words=512;fifo_flags=0xEA;now_ms+=20;DT_BleVibDrain();
  assert(CommStatusByCode[COMM_STATUS_OVERFLOW]==COMM_SENSOR_VIBRATION && logs==0);
  DT_VibDiagReport();assert(logs==10 && strstr(report,"stop=fifo_overrun status=4"));

  begin();
  for (unsigned i=0;i<51;i++)capture(160);
  assert(CommBleVibCount==2040 && CommBleVibActive);
  fifo_words=160;DT_BleVibDrain();++now_ms;DT_BleVibDrain();
  assert(!CommBleVibActive && VibStreamDiag.queue_peak==2048);
  DT_VibDiagReport();assert(strstr(report,"stop=ram_queue_full status=4"));

  begin();status_result=HAL_ERROR;DT_BleVibDrain();
  assert(VibStreamDiag.reason==DT_VIB_STOP_STATUS_ERROR && VibStreamDiag.status_errors==1);
  begin();data_result=HAL_ERROR;DT_BleVibDrain();DT_BleVibDrain();
  assert(VibStreamDiag.reason==DT_VIB_STOP_DATA_ERROR && VibStreamDiag.raw_read==0);
  begin();capture(160);send_result=COMM_HARDWARE_ERROR;DT_CommSendTask();
  assert(VibStreamDiag.reason==DT_VIB_STOP_SEND_ERROR && VibStreamDiag.send_errors==1);
  begin();DT_BleVibDrain();assert(dma_bytes);
  DT_VibDiagStop(DT_VIB_STOP_DISCONNECT);DT_StopVibStream();
  assert(!dma_bytes && !CommBleVibActive && VibStreamDiag.reason==DT_VIB_STOP_DISCONNECT);

  begin();
  uint32_t sent=0;
  for (unsigned burst=0;burst<2000U;++burst)
  {
    now_ms+=4U;
    capture(133);
    /* A 20 ms send stall after every 250 ms. FIFO continues to be serviced. */
    if (burst%50U < 4U) continue;
    while (CommBleVibCount>=37U)
    {
      DT_CommSendTask();
      expect_wave(sent*4U,37U);
      sent+=37U;
    }
  }
  assert(VibStreamDiag.raw_read==266000U && VibStreamDiag.samples==sent);
  assert(VibStreamDiag.queue_peak<256U && VibStreamDiag.full_packets==VibStreamDiag.packets);

  begin();
  Custom_APP_BleConnectionEventEnd();
  for (unsigned event=1;event<=18U;++event)
  {
    for (unsigned done=0;done<event;++done) Custom_APP_BleWaveNotificationComplete();
    Custom_APP_BleConnectionEventEnd();
  }
  Custom_APP_BleWaveNotificationComplete(); /* unclosed tail window */
  DT_StopVibStream();
  Custom_APP_BleConnectionEventEnd();Custom_APP_BleWaveNotificationComplete();
  DT_VibDiagReport();
  assert(logs==10 && strstr(report,"events=19 fe91_done=172 in_windows=171 tail=1 max=18"));
  assert(strstr(report,"n0=1 n1=1 n2=1 n3=1 n4=1 n5=1 n6=1 n7=1 n8plus=11"));
  assert(strstr(report,"first=4 counts=3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18"));
  begin();
  CommActiveFactor=2U;
  CommBleNorPhase=DT_BLE_NOR_CAPTURE;CommBleNorTarget=253U;
  DT_VibDiagBegin();
  nor_page_busy=1U;
  capture(133);
  assert(nor_count==67U && !nor_flushed && !CommBleNorCommitted);
  DT_CommSendTask();assert(submits==0U);
  ++now_ms;nor_page_busy=0U;DT_BleVibDrain();
  send_result=COMM_BUSY;DT_CommSendTask();expect_wave(0,37);
  memcpy(pending,CommFrame,CommFrameLength);
  now_ms+=2U;send_result=COMM_OK;DT_CommSendTask();
  assert(!memcmp(pending,last_frame,last_length) && nor_reads==0U);
  assert(VibStreamDiag.nor_live_packets==1U && VibStreamDiag.samples==37U);
  nor_wait_flush=1U;
  capture(130);
  assert(CommRawIndex==253U && nor_count==127U && CommBleSourceDone && !nor_flushed);
  DT_CommSendTask();expect_wave(74,37);
  DT_CommSendTask();
  assert(CommBleNorOffset==74U && !CommStatusByCode[COMM_STATUS_COMPLETE]);
  nor_wait_flush=0U;DT_BleVibDrain();
  assert(nor_flushed && CommBleNorPhase==DT_BLE_NOR_REPLAY && CommBleNorOffset==74U);
  ++now_ms;DT_CommSendTask();expect_wave(148,37);
  DT_CommSendTask();expect_wave(222,16);
  DT_CommSendTask();
  assert(CommStatusByCode[COMM_STATUS_COMPLETE]==COMM_SENSOR_VIBRATION);
  assert(VibStreamDiag.samples==127U && !CommBleVibActive);
  DT_VibDiagReport();
  assert(strstr(report,"path=ble-nor stop=window_complete"));
  assert(strstr(report,"committed_bytes=762 live_packets=1 live_samples=37"));

  /* Leave BLE behind for more than one full RAM-ring turnover. */
  begin();CommBleNorPhase=DT_BLE_NOR_CAPTURE;CommBleNorTarget=10000U;
  DT_VibDiagBegin();
  for (unsigned burst=0;burst<25U;++burst) capture(160);
  nor_page_busy=1U;capture(160);
  assert(nor_count==2080U && !DT_BleNorOffsetInRam() && !nor_reads);
  DT_BleVibDrain();DT_CommSendTask();
  assert(!submits && !nor_reads);
  ++now_ms;nor_page_busy=0U;DT_BleVibDrain();
  assert(nor_reads==1U && CommBleNorPrefetched==37U);
  DT_CommSendTask();expect_wave(0,37);
  DT_CommSendTask();expect_wave(74,37);
  assert(nor_reads==1U && VibStreamDiag.nor_live_samples==74U);

  begin();CommBleNorPhase=DT_BLE_NOR_CAPTURE;CommBleNorTarget=300U;
  nor_fail=1U;DT_BleVibDrain();
  assert(nor_aborts==1U && !CommBleVibActive && submits==0U);
  assert(CommStatusByCode[COMM_STATUS_FAULT]==COMM_SENSOR_VIBRATION);
  CommActiveFactor=4U;
  puts("PASS: live send after page commit, lag recovery across RAM wrap, exact tail and retries, flash failure.");
  puts("PASS: DMA service independent of metadata and BUSY, exact retry bytes, ring wrap, sample indices, tail drain, distinct overflow sources, SPI errors and repeated stalls.");
  return 0;
}
