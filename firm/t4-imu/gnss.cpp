#define _GNSS_CPP_

#include        <stdio.h>
#include        <stdlib.h>
#include        <stdint.h>
#include        <time.h>
#include        <inttypes.h>

#include        <Arduino.h>
#include        <QNEthernet.h>
#include        <SparkFun_u-blox_GNSS_v3.h>
#include        <u-blox_config_keys.h>

#include        "config.h"
#include        "system.h"
#include        "network.h"
#include        "packet.h"
#include        "ptp.h"
#include        "lora.h"

#include        "gnss.h"

#define GNSS_DEBUG_SHOW_PACKET_ENABLE   0
#define GNSS_DEBUG_SHOW_CLAS_RTCM       0

#define GNSS_MON_VER_PAYLOAD_SIZE       512

class SFE_UBLOX_GNSS_SERIAL_EX : public SFE_UBLOX_GNSS_SERIAL {
public:
  struct {
    char    swVersion[30];
    char    hwVersion[10];
    uint8_t extensionNo;
    char    extension[10][30];
  } minfo;

  bool getModuleInfo(uint16_t maxWait = 1100) {
    memset(&minfo, 0, sizeof(minfo));
    uint8_t customPayload[GNSS_MON_VER_PAYLOAD_SIZE];
    ubxPacket customCfg = {0, 0, 0, 0, 0, customPayload, 0, 0,
                           SFE_UBLOX_PACKET_VALIDITY_NOT_DEFINED,
                           SFE_UBLOX_PACKET_VALIDITY_NOT_DEFINED};
    customCfg.cls = UBX_CLASS_MON;
    customCfg.id  = UBX_MON_VER;
    customCfg.len = 0;
    customCfg.startingSpot = 0;
    if (sendCommand(&customCfg, maxWait) != SFE_UBLOX_STATUS_DATA_RECEIVED) return false;
    uint16_t pos = 0;
    for (int i = 0; i < 30; i++) minfo.swVersion[i] = customPayload[pos++];
    for (int i = 0; i < 10; i++) minfo.hwVersion[i] = customPayload[pos++];
    while (customCfg.len >= pos + 30 && minfo.extensionNo < 10) {
      for (int i = 0; i < 30; i++) {
        minfo.extension[minfo.extensionNo][i] = customPayload[pos++];
      }
      minfo.extensionNo++;
    }
    return true;
  }

  int getModuleType(uint16_t maxWait = 1100) {
    if (!getModuleInfo(maxWait)) return GNSS_MODULE_UNKNOWN;
    for (int i = 0; i < minfo.extensionNo; i++) {
      if      (strstr(minfo.extension[i], "MOD="GNSS_MODULE_TEXT_F9P))  return GNSS_MODULE_F9P;
      else if (strstr(minfo.extension[i], "MOD=ZED-X20P")) return GNSS_MODULE_X20P;
      else if (strstr(minfo.extension[i], "MOD=ZED-F20P")) return GNSS_MODULE_F20P;
    }
    return GNSS_MODULE_UNKNOWN;
  }
};

static SFE_UBLOX_GNSS_SERIAL_EX  GnssDev;
static SFE_UBLOX_GNSS_SERIAL_EX  GnssDevClas;

struct _stGnss {
  int64_t               tSecPrev;

  SFE_UBLOX_GNSS_SERIAL_EX *dev;
  HardwareSerial           *devSerial;
  //uint8_t                  devSerialRxBuf[CONGIG_GNSS_SERIAL_RXBUF_SIZE];

  SFE_UBLOX_GNSS_SERIAL_EX *devClas;
  HardwareSerial            *devSerialClas;
  //uint8_t                   devSerialRxBufClas[CONGIG_GNSS_SERIAL_CLAS_RXBUF_SIZE];

  int                       moduleType;

  int                   week;
  int                   msecOfWeek;
  int                   leapSec;        // leap time from 1980 (GPS time)

  struct tm             tmGpsUtc;
  time_t                tGpsUtc;
  time_t                tai;
  int32_t               nano;

  uint8_t               seq;
  uint8_t               seqPps;

  int                   fixValue;
#define GNSS_FIXVALUE_INVALID    (-1)
#define GNSS_FIXVALUE_NO_FIX     0
#define GNSS_FIXVALUE_2D         1
#define GNSS_FIXVALUE_3D         2
#define GNSS_FIXVALUE_3D_DGNSS   3
#define GNSS_FIXVALUE_3D_FLOAT   4
#define GNSS_FIXVALUE_3D_FIXED   5
#define GNSS_FIXVALUE_TIMEONLY   6

  int                   cntLock;        // +2 pps intr, -1 every 1sec

  struct _stPacketGnssPvt   pktLatest;


  enum debug_mode       debug;
  uint32_t              t1Sec;

  int64_t               llhAverageLatitude;
  int64_t               llhAverageLongitude;
  int64_t               llhAverageHeight;
  int64_t               llhAverage_hMSL;
  int                   llhAverageCount;

  int                   fBaseStation;
};
static struct _stGnss   gnss;

DMAMEM static uint8_t   gnssDevSerialRxBuf[CONGIG_GNSS_SERIAL_RXBUF_SIZE];
DMAMEM static uint8_t   gnssDevSerialRxBufClas[CONGIG_GNSS_SERIAL_CLAS_RXBUF_SIZE];


#define GNSS_TYPE_NOFIX         0
#define GNSS_TYPE_2D            2
#define GNSS_TYPE_3D            3
#define GNSS_TYPE_TIME          5
#define GnssIsNoFix(type, flags)        (type == GNSS_TYPE_NOFIX)
#define GnssIs2d(type, flags)           (type == GNSS_TYPE_2D)
#define GnssIs3d(type, flags)           (type == GNSS_TYPE_3D   && !(flags & 2))
#define GnssIs3dDgnss(type, flags)      (type == GNSS_TYPE_3D   &&  (flags & 2) && (flags & 0xc0) == 0x00)
#define GnssIs3dFloat(type, flags)      (type == GNSS_TYPE_3D   &&  (flags & 2) && (flags & 0xc0) == 0x40)
#define GnssIs3dFixed(type, flags)      (type == GNSS_TYPE_3D   &&  (flags & 2) && (flags & 0xc0) == 0x80)
#define GnssIsTime(type, flags)         (type == GNSS_TYPE_TIME)

static const char       gnssFixText_NoFix[]             = "NO FIX";
static const char       gnssFixText_DeadReckoning[]     = "Dead Reckoning";
static const char       gnssFixText_2dFix[]             = "2D FIX";
static const char       gnssFixText_3dFix[]             = "3D";
static const char       gnssFixText_3dFixDgnss[]        = "3D/DGNSS";
static const char       gnssFixText_3dFixFloat[]        = "3D/DGNSS/FLOAT";
static const char       gnssFixText_3dFixFixed[]        = "3D/DGNSS/FIXED";
static const char       gnssFixText_GnssDeadReckoning[] = "GNSS+Dead Reckoning combined";
static const char       gnssFixText_TimeOnly[]          = "TIME ONLY";



void
GnssInit(void)
{
  int           re;
  uint32_t      val;

  memset(&gnss, 0, sizeof(gnss));
  gnss.fixValue = GNSS_FIXVALUE_INVALID;

  // setup main module
  GnssInitModule();

  if(SystemGetBoardId() == CONFIG_BOARDID_T4_IMU_PTPGM) {
    // setup clas
    GnssInitModuleClas();
    // set tmode to the main module
    GnssInitModuleTmode();
  }

  return;
}


static void
GnssInitModule(void)
{
  int           re;
  uint32_t      val;

  // set data pointer
  gnss.devSerial = &CONFIG_GNSS_SERIAL_IF;
  CONFIG_GNSS_SERIAL_IF.addMemoryForRead(gnssDevSerialRxBuf, sizeof(gnssDevSerialRxBuf));
  gnss.devSerial->begin(CONGIG_GNSS_SERIAL_BAUD);
  gnss.devSerial->setTimeout(0);
  gnss.dev = &GnssDev;

#if GNSS_DEBUG_SHOW_PACKET_ENABLE
  gnss.dev->enableDebugging(Serial);
#endif

  gnss.dev->setRTCMBufferSize(2048);
  gnss.dev->setPacketCfgPayloadSize(GNSS_MON_VER_PAYLOAD_SIZE);
  // begin the gnss library
  gnss.dev->begin(*gnss.devSerial, 10, true);

  // set the serial baud
  GnssInitSetBaud(gnss.dev, gnss.devSerial);
  val =  CONGIG_GNSS_SERIAL_BAUD;
  re = gnss.dev->setVal32(UBLOX_CFG_UART1_BAUDRATE, val, VAL_LAYER_RAM, 100);
  Serial.printf("# gnss: UART1_BAUDRATE = %d... done\n", val);
  gnss.devSerial->begin(CONGIG_GNSS_SERIAL_BAUD);

  // detect module type
  gnss.moduleType = gnss.dev->getModuleType();
  static const char *moduleTypeText[] = {
    GNSS_MODULE_TEXT_UNKNOWN, GNSS_MODULE_TEXT_F9P,
    GNSS_MODULE_TEXT_X20P,    GNSS_MODULE_TEXT_F20P
  };
  int mtype = gnss.moduleType;
  if (mtype < 0 || mtype >= (int)(sizeof(moduleTypeText)/sizeof(moduleTypeText[0])))
    mtype = 0;
  Serial.printf("# gnss: moduleType = %d [%s]\n", gnss.moduleType, moduleTypeText[mtype]);

  // set basic settings
  val = 1;
  re = gnss.dev->setVal32(UBLOX_CFG_MSGOUT_UBX_NAV_TIMELS_UART1, val);
  Serial.printf("# gnss: MSGOUT_UBX_NAV_TIMELS_UART1 = %d... %s\n", val, re?"done": "ng");

  val = 1;
  re = gnss.dev->setVal32(UBLOX_CFG_NMEA_SVNUMBERING, val);
  Serial.printf("# gnss: NMEA_SVNUMBERING = %d... %s\n", val, re?"done": "ng");

  val = 1;
  re = gnss.dev->setVal8(UBLOX_CFG_NMEA_HIGHPREC, val);
  Serial.printf("# gnss: NMEA_HIGHPREC = %d... %s\n", val, re?"done": "ng");

  val = 1000;
  re = gnss.dev->setVal16(UBLOX_CFG_RATE_MEAS, val);
  Serial.printf("# gnss: RATE_MEAS = %d... %s\n", val, re?"done": "ng");

  val = 1000 * 1000;
  re = gnss.dev->setVal32(UBLOX_CFG_TP_PERIOD_LOCK_TP1, val);
  Serial.printf("# gnss: TP_PERIOD_LOCK_TP1 = %d... %s\n", val, re?"done": "ng");

  val =  100 * 1000;
  re = gnss.dev->setVal32(UBLOX_CFG_TP_LEN_LOCK_TP1, val);
  Serial.printf("# gnss: TP_LEN_LOCK_TP1 = %d... %s\n", val, re?"done": "ng");

  val =  CONFIG_GNSS_RATE_MEAS;
  re = gnss.dev->setVal32(UBLOX_CFG_RATE_MEAS, val);
  Serial.printf("# gnss: RATE_MES = %d... %s\n", val, re?"done": "ng");

  //gnss.dev->setAutoPVT(true);
  gnss.dev->setAutoPVTcallbackPtr(GnssCallbackPvt);
  gnss.dev->setAutoHPPOSLLHcallbackPtr(GnssCallbackHpPosLLH);
  gnss.dev->setRTCM1005callbackPtr(GnssCallbackRtcm1005);
}
static void
GnssInitModuleTmode(void)
{
  int           re;
  uint32_t      val;

  val = 0;
  re = gnss.dev->setVal32( UBLOX_CFG_TMODE_MODE, val);
  Serial.printf("# gnss: TIME_MODE = %d... %s\n", val, re?"done": "ng");

#if 0
  val = 1;
  re = gnss.dev->setVal32( UBLOX_CFG_TMODE_MODE, val);
  Serial.printf("# gnss: TIME_MODE = %d... %s\n", val, re?"done": "ng");

  val = 300;
  re = gnss.dev->setVal32(UBLOX_CFG_TMODE_SVIN_MIN_DUR, val);
  Serial.printf("# gnss: TIME_MODE = %d... %s\n", val, re?"done": "ng");

  val = 5000;
  re = gnss.dev->setVal32(UBLOX_CFG_TMODE_SVIN_ACC_LIMIT, val);
  Serial.printf("# gnss: TIME_MODE = %d... %s\n", val, re?"done": "ng");
#endif

  val = 1;
  re = gnss.dev->setVal32(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1005_UART1, val);
  Serial.printf("# gnss: RTCM_3X_TYPE1005 = %d... %s\n", val, re?"done": "ng");

  val = 1;
  re = gnss.dev->setVal32(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1074_UART1, val);              // GPS
  Serial.printf("# gnss: RTCM_3X_TYPE1074 = %d... %s\n", val, re?"done": "ng");

#if 0
  val = 1;
  re = gnss.dev->setVal32(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1114_UART1, val);              // QZSS  ZED-F9P is not support yet
  Serial.printf("# gnss: RTCM_3X_TYPE1114 = %d... %s\n", val, re?"done": "ng");
#endif

  val = 1;
  re = gnss.dev->setVal32(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1094_UART1, val);              // GALILEO
  Serial.printf("# gnss: RTCM_3X_TYPE1094 = %d... %s\n", val, re?"done": "ng");

  return;
}
static void
GnssInitModuleClas(void)
{
  int           re;
  uint32_t      val;

  // set data pointer
  gnss.devSerialClas = &CONFIG_GNSS_SERIAL_CLAS_IF;
  CONFIG_GNSS_SERIAL_CLAS_IF.addMemoryForRead(gnssDevSerialRxBufClas, sizeof(gnssDevSerialRxBufClas));
  gnss.devSerialClas->begin(CONGIG_GNSS_SERIAL_CLAS_BAUD);
  gnss.devSerialClas->setTimeout(0);
  gnss.devClas = &GnssDevClas;

  // begin the gnss library of D9C
  gnss.devClas->begin(*gnss.devSerialClas, 10, true);

  // set the serial baud
  GnssInitSetBaud(gnss.devClas, gnss.devSerialClas);
  val =  CONGIG_GNSS_SERIAL_BAUD;
  re = gnss.devClas->setVal32(UBLOX_CFG_UART1_BAUDRATE, val, VAL_LAYER_RAM, 100);
  Serial.printf("# gnss: D9C UART1_BAUDRATE = %d... done\n", val);
  gnss.devSerialClas->begin(CONGIG_GNSS_SERIAL_BAUD);

  // set callback of D9C
  gnss.devClas->setRXMQZSSL6messageCallbackPtr(GnssCallbackQzssL6);

  return;
}


int
GnssGetModuleType(void)
{
  return gnss.moduleType;
}


void
GnssLoop(void)
{
#if  0
  while(gnss.devSerial->available() > 0) {
    Serial.printf("%c", gnss.devSerial->read());
  }
#endif

  gnss.dev->checkUblox();
  gnss.dev->checkCallbacks();

  if(SystemGetBoardId() == CONFIG_BOARDID_T4_IMU_PTPGM) {
    gnss.devClas->checkUblox();
    gnss.devClas->checkCallbacks();

    if(gnss.fixValue == GNSS_FIXVALUE_TIMEONLY) {
      GnssRecvRtcm();
    }
  }

  if((gnss.t1Sec - SystemGetCounter()) >= 1000) {
    gnss.t1Sec = SystemGetCounter();

    if(SystemGetBoardId() == CONFIG_BOARDID_T4_IMU_PTPGM) {
      GnssDetectFixType();
      GnssChangeBaseStation();
    }

    if(gnss.cntLock > 0) gnss.cntLock--;
  }

  return;
}


static int  gnssBaudScanList[] = {921600, 38400, 57600, 115200, 230400, 460800,
                                  1200, 2400, 4800, 9600, 19200, 1000000, 2000000};
static void
GnssInitSetBaud(SFE_UBLOX_GNSS_SERIAL *dev, HardwareSerial *devSerial)
{
  for(int i = 0; i < (int)(sizeof(gnssBaudScanList)/sizeof(int)); i++) {
    Serial.printf("# gnss: auto baud [%d]   \r", gnssBaudScanList[i]);
    devSerial->begin(gnssBaudScanList[i]);
    if (dev->isConnected()) {
      break;
    }
  }
  Serial.println("");

  return;
}


static void
GnssCallbackPvt(UBX_NAV_PVT_data_t *pPVT)
{
  int64_t                       adjTaiSec;
  int32_t                       adjTaiNano;

  struct _stPacketGnssPvt       *pPkt;

  sfe_ublox_ls_src_e            src;
  src = SFE_UBLOX_LS_SRC_GPS;
  gnss.leapSec = gnss.dev->getCurrentLeapSeconds(src, 10);

  if(pPVT->flags3.bits.invalidLlh) goto fail;

  gnss.tmGpsUtc.tm_year  = pPVT->year - 1900;
  gnss.tmGpsUtc.tm_mon   = pPVT->month-1;
  gnss.tmGpsUtc.tm_mday  = pPVT->day;
  gnss.tmGpsUtc.tm_hour  = pPVT->hour;
  gnss.tmGpsUtc.tm_min   = pPVT->min;
  gnss.tmGpsUtc.tm_sec   = pPVT->sec;

  gnss.tGpsUtc = timegm(&gnss.tmGpsUtc);
  gnss.tai     = gnss.tGpsUtc + gnss.leapSec + CONFIG_TIME_LEAPSEC_BWT_1970TO1980;
  gnss.nano    = pPVT->nano;

  adjTaiSec  = gnss.tai;
  adjTaiNano = pPVT->nano;
  if(pPVT->nano<0) {
    adjTaiSec--;
    adjTaiNano += CONFIG_GNSS_VAL10E9;
  }

  gnss.msecOfWeek = pPVT->iTOW;

  pPkt                  = &gnss.pktLatest;

  // header
  pPkt->hdr.type        = PACKET_TYPE_GNSS_INT64;
  pPkt->hdr.id          = 0;
  pPkt->hdr.seq         = gnss.seq;
  pPkt->hdr.tai_secH    = (adjTaiSec >> 32) & 0xff;
  pPkt->hdr.tai_sec     =  adjTaiSec & 0xffffffff;
  pPkt->hdr.tai_nsec    =  adjTaiNano;
  pPkt->hdr.ts_1MHz     = SystemGetCounter1MHz();

  // epoch time from UTC
  pPkt->epochtime       = (uint64_t)gnss.tGpsUtc;

  // gnss data
  pPkt->iTOW            = pPVT->iTOW;           // unit ms

  pPkt->year            = pPVT->year;           // UTC
  pPkt->month           = pPVT->month;
  pPkt->day             = pPVT->day;
  pPkt->hour            = pPVT->hour;
  pPkt->min             = pPVT->min;
  pPkt->sec             = pPVT->sec;
  pPkt->valid           = pPVT->valid.all;

  pPkt->tAcc            = pPVT->tAcc;           // unit ns    time accuracy
  pPkt->nano            = pPVT->nano;

  pPkt->fixType         = pPVT->fixType;        // 0:NoFix, 1:DeadReckoningOnly, 2:2dFix, 3:3dFix, 5:TimeOnly
  pPkt->flags           = pPVT->flags.all;
  pPkt->flags2          = pPVT->flags2.all;
  pPkt->numSV           = pPVT->numSV;          // pcs
  pPkt->height          = pPVT->height*10LL;    // unit 0.1mm (ublox output in mm)

  pPkt->lat             = pPVT->lat * 100LL;    // unit 10^-9 deg (ublox output is 10^-7)

  pPkt->lon             = pPVT->lon * 100LL;    // unit 10^-9 deg (ublox output is 10^-7)

  pPkt->hMSL            = pPVT->hMSL*10;        // unit 0.1mm  hMSL (ublox output in mm)
  pPkt->hAcc            = pPVT->hAcc*10;        // unit 0.1mm  horizontal accuracy (ublox output in mm)

  pPkt->vAcc            = pPVT->vAcc*10;        // unit mm    vertical accuracy
  pPkt->velN            = pPVT->velN;           // unit mm/s  to N is plus

  pPkt->velE            = pPVT->velE;           // unit mm/s  to E is plus
  pPkt->velD            = pPVT->velD;           // unit mm/s  to down is plus

  pPkt->gSpeed          = pPVT->gSpeed;         // unit mm/s
  pPkt->headMot         = pPVT->headMot;        // unit 10^-6 deg

  pPkt->sAcc            = pPVT->sAcc;           // unit mm/s  speed accuracy
  pPkt->headAcc         = pPVT->headAcc;        // unit 10^-6 deg   head accuracy

  pPkt->pDOP            = pPVT->pDOP;
  pPkt->flags3          = pPVT->flags3.all;

  pPkt->headVeh         = pPVT->headVeh;        // unit 10^-6 deg
  pPkt->magDec          = pPVT->magDec;

  pPkt->magAcc          = pPVT->magAcc;

  PacketCalcSumAndFillHeader((struct _stPacketGeneric *)pPkt, sizeof(struct _stPacketGnssPvt));

  NetworkSendUdp((uint8_t *)pPkt, sizeof(struct _stPacketGnssPvt));


  if(gnss.debug & GNSS_DEBUG_SHOW_TIME) {
    struct tm   *pUtc;
    Serial.printf("gps utc  %4d/%2d/%2d %2d:%2d:%2d (%lld.%09ld, ls:%d)\n",
                  gnss.tmGpsUtc.tm_year+1900, gnss.tmGpsUtc.tm_mon, gnss.tmGpsUtc.tm_mday,
                  gnss.tmGpsUtc.tm_hour, gnss.tmGpsUtc.tm_min, gnss.tmGpsUtc.tm_sec,
                  gnss.tGpsUtc,
                  gnss.nano,
                  gnss.leapSec + CONFIG_TIME_LEAPSEC_BWT_1970TO1980
                  );

    pUtc = gmtime(&gnss.tai);
    Serial.printf("tai      %4ld/%2ld/%2ld %2ld:%2ld:%2ld (%lld.%09ld)\n",
                  pUtc->tm_year+1900, pUtc->tm_mon, pUtc->tm_mday,
                  pUtc->tm_hour, pUtc->tm_min, pUtc->tm_sec,
                  adjTaiSec,
                  adjTaiNano
                  );
  }


  if(gnss.debug & GNSS_DEBUG_SHOW_PVT) {
    char        buf[256];
    int         len = 0;
    int         msec;
    if(pPVT->nano < 0) {
      msec = 0;
    } else {
      msec        = pPVT->nano >> 14;
      msec        = msec * ((16384 * 16384) / 15625);        // 1024*1024 / 1000,000
      msec       += 1<<19;
      msec      >>= 20;
    }
    int32_t     nano;
    nano = (pPVT->nano<0)? CONFIG_GNSS_VAL10E9+pPVT->nano: pPVT->nano;

    int         fixValue;
    fixValue = GnssGetFixTypeValue();

    len  = sprintf(buf + len, "gps NAV PVT %lld.%09ld", gnss.tai, nano);
    len += sprintf(buf + len, " %04d%02d%02d%02d%02d%02d%03d %09ld", pPVT->year, pPVT->month, pPVT->day, pPVT->hour, pPVT->min, pPVT->sec, msec, pPVT->nano);
    len += sprintf(buf + len, " %ld: %ld %ld %ld (%4d %4d) ", pPVT->iTOW, pPVT->lat, pPVT->lon, pPVT->hMSL, (int)pPVT->hAcc*10, (int)pPVT->vAcc*10);
    len += sprintf(buf + len, " %ld %ld %ld", pPVT->gSpeed, pPVT->headMot, pPVT->headAcc);
    len += sprintf(buf + len, " %d(%d) %s\n", pPVT->fixType, pPVT->flags.bits.carrSoln, GnssGetFixValueText(fixValue));
    //GnssGetFixTypeText(pPVT->fixType, (int)pPVT->flags.all)

    Serial.print(buf);
  }

  if(gnss.cntLock < CONFIG_GNSS_LOCK_COUNT * 2) gnss.cntLock += 2;

  gnss.seq++;

fail:
 return;
}


static void
GnssCallbackHpPosLLH(UBX_NAV_HPPOSLLH_data_t *pHpPos)
{
  struct _stPacketGnssPvt       *pPkt;
  pPkt = &gnss.pktLatest;

  if(!pHpPos->flags.bits.invalidLlh && pPkt->iTOW == pHpPos->iTOW) {

    // update HPPOSLLH
    pPkt->lat    = pHpPos->lat  * 100LL + pHpPos->latHp;
    pPkt->lon    = pHpPos->lon  * 100LL + pHpPos->lonHp;
    pPkt->hMSL  += pHpPos->hMSLHp;
    pPkt->height+= pHpPos->heightHp;
    pPkt->hAcc   = pHpPos->hAcc;
    pPkt->vAcc   = pHpPos->vAcc;

    PacketCalcSumAndFillHeader((struct _stPacketGeneric *)pPkt, sizeof(struct _stPacketGnssPvt));

    NetworkSendUdp((uint8_t *)pPkt, sizeof(struct _stPacketGnssPvt));


    if(gnss.debug & GNSS_DEBUG_SHOW_HPPOSLLH) {
      Serial.printf("gps NAV HP POSLLH                                            %ld: %lld %lld %ld (%4d %4d) ",
                    gnss.pktLatest.iTOW, gnss.pktLatest.lat, gnss.pktLatest.lon, gnss.pktLatest.hMSL, pPkt->hAcc, pPkt->vAcc);

      Serial.printf(" %d(%d) %s\n", pPkt->fixType, pPkt->flags>>6, GnssGetFixTypeText(pPkt->fixType, (int)pPkt->flags));

    }

    // calc pos average
    if((pPkt->hAcc <= CONFIG_GNSS_CALCAVE_THRESHOLD_HLLH      && pPkt->vAcc <= CONFIG_GNSS_CALCAVE_THRESHOLD_VLLH      && SystemGetBoardId() == CONFIG_BOARDID_T4_PTPGM) ||
       (pPkt->hAcc <= CONFIG_GNSS_CALCAVE_THRESHOLD_HLLH_CLAS && pPkt->vAcc <= CONFIG_GNSS_CALCAVE_THRESHOLD_VLLH_CLAS && SystemGetBoardId() == CONFIG_BOARDID_T4_IMU_PTPGM) ) {
      if(gnss.fixValue == GNSS_FIXVALUE_3D_FIXED || gnss.fixValue == GNSS_FIXVALUE_3D_FLOAT)  {
        gnss.llhAverageLatitude  += pPkt->lat;
        gnss.llhAverageLongitude += pPkt->lon;
        gnss.llhAverageHeight    += pPkt->height;
        gnss.llhAverage_hMSL     += pPkt->hMSL;
        gnss.llhAverageCount++;
      }
    }

  } else {
    Serial.printf("# gpss pos llh -------skip  iTOW:%d %d\n", pPkt->iTOW, pHpPos->iTOW);

  }

  return;
}


static void
GnssCallbackQzssL6(UBX_RXM_QZSSL6_message_data_t *msg)
{
#if GNSS_DEBUG_SHOW_CLAS_RTCM
  uint16_t len = msg->lengthLSB | (uint16_t(msg->lengthMSB) << 8);

  Serial.print("QZSS L6 received: ");
  Serial.println(len);

  Serial.printf("[b5 62 %02x %02x] ", msg->lengthLSB, msg->lengthMSB);
  for (int i = 0; i < len; i++) {
    Serial.printf("%02X ", msg->payload[i]);
  }
  Serial.printf("[xx xx]\n");
#endif

  if(gnss.fixValue != GNSS_FIXVALUE_TIMEONLY) {
    uint16_t    payloadLen = msg->lengthLSB | (uint16_t(msg->lengthMSB) << 8);

    // UBX frame: sync(2) + class/id(2) + len(2) + payload + cksum(2)
#define HEADFOOT_SIZE   (6+2)
    uint16_t    frameLen = payloadLen + HEADFOOT_SIZE;
    uint8_t     frame[512];  // max QZSSL6 payload is ~264 bytes

    frame[0] = 0xB5;
    frame[1] = 0x62;
    frame[2] = 0x02;         // UBX-RXM class
    frame[3] = 0x73;         // QZSSL6 message id
    frame[4] = msg->lengthLSB;
    frame[5] = msg->lengthMSB;
    if(payloadLen > sizeof(frame) - 8) payloadLen = sizeof(frame) - HEADFOOT_SIZE;
    memcpy(&frame[6], msg->payload, payloadLen);

    // Fletcher checksum (over bytes 2..5+payloadLen)
    uint8_t     ckA = 0, ckB = 0;
    for(int i = 2; i < 6 + payloadLen; i++) {
      ckA += frame[i];
      ckB += ckA;
    }
    frame[6 + payloadLen]     = ckA;
    frame[6 + payloadLen + 1] = ckB;

    // send to ZED_F9P
    //gnss.devSerial->write(frame, frameLen);           // serial direct
    gnss.dev->pushRawData(frame, frameLen);             // thr the gnss lib

    LoraSend((const char *)frame, frameLen);
  }

  return;
}


static void
GnssCallbackRtcm1005(RTCM_1005_data_t *pRtcm)
{
  return;
}


int
GnssGetTime(timespec *ptm)
{
  int result = -1;

  if(gnss.cntLock >= CONFIG_GNSS_LOCK_COUNT) {
    ptm->tv_sec   = gnss.tai;
    ptm->tv_nsec  = gnss.nano;

    result = 1;
  } else {
    ptm->tv_sec   = 0;
    ptm->tv_nsec  = 0;
  }

  return result;
}


void
GnssInterruptPps(void)
{
  struct _stPacketGnssPps       pkt;

  gnss.tai++;

  // header
  pkt.hdr.type        = PACKET_TYPE_GNSS_PPS;
  pkt.hdr.id          = 0;
  pkt.hdr.seq         = gnss.seqPps;
  pkt.hdr.tai_secH    = (gnss.tai >> 32) & 0xff;
  pkt.hdr.tai_sec     =  gnss.tai & 0xffffffff;
  pkt.hdr.tai_nsec    = 0;
  pkt.hdr.ts_1MHz     = SystemGetCounter1MHz();

  // epoch time from UTC
  pkt.epochtime       = (uint64_t)gnss.tGpsUtc + 1;
  pkt.tai             = (uint64_t)gnss.tai;

  PacketCalcSumAndFillHeader((struct _stPacketGeneric *)&pkt, sizeof(struct _stPacketGnssPps));
  NetworkSendUdp((uint8_t *)&pkt, sizeof(struct _stPacketGnssPps));

  gnss.seqPps++;

  return;
}


void
GnssSetDebugMode(uint32_t v, uint32_t mask)
{
  uint32_t      tmp;

  tmp = gnss.debug & ~mask;
  gnss.debug = (  enum debug_mode )(tmp | (v & mask));

  return;
}


void
GnssCommand(int ac, char *av[])
{
  if(       !strcmp(av[1], "showpvt")) {
    enum debug_mode     val = GNSS_DEBUG_SHOW_PVT;
    if(av[2][0] == '1') {
      GnssSetDebugMode(val, val);
    } else {
      GnssSetDebugMode(0, val);
    }

 } else if(!strcmp(av[1], "showllh")) {
    enum debug_mode     val = GNSS_DEBUG_SHOW_HPPOSLLH;
    if(av[2][0] == '1') {
      GnssSetDebugMode(val, val);
    } else {
      GnssSetDebugMode(0, val);
    }

  } else if(!strcmp(av[1], "showtime")) {
    enum debug_mode     val = GNSS_DEBUG_SHOW_TIME;
    if(av[2][0] == '1') {
      GnssSetDebugMode(val, val);
    } else {
      GnssSetDebugMode(0, val);
    }

  } else if(!strcmp(av[1], "llhave")) {
    Serial.printf("LLH average latitude: %lld, longitude: %lld, height: %lld, hMSL: %lld  count: %ld\n",
                  (gnss.llhAverageLatitude / gnss.llhAverageCount),
                  (gnss.llhAverageLongitude / gnss.llhAverageCount),
                  (gnss.llhAverageHeight / gnss.llhAverageCount),
                  (gnss.llhAverage_hMSL / gnss.llhAverageCount),
                  gnss.llhAverageCount);

  } else if(!strcmp(av[1], "llhclr")) {
    gnss.llhAverageLatitude  =0.0;
    gnss.llhAverageLongitude =0.0;
    gnss.llhAverageHeight    =0.0;
    gnss.llhAverage_hMSL     =0.0;
    gnss.llhAverageCount     =0;

  }

  return;
}


static int
GnssGetFixTypeValue(void)
{
  int   val = 0;
  struct _stPacketGnssPvt   *pkt = &gnss.pktLatest;

  if(       GnssIsNoFix(pkt->fixType, pkt->flags))   { val = GNSS_FIXVALUE_NO_FIX;
  } else if(GnssIs2d(pkt->fixType, pkt->flags))      { val = GNSS_FIXVALUE_2D;
  } else if(GnssIs3d(pkt->fixType, pkt->flags))      { val = GNSS_FIXVALUE_3D;
  } else if(GnssIs3dDgnss(pkt->fixType, pkt->flags)) { val = GNSS_FIXVALUE_3D_DGNSS;
  } else if(GnssIs3dFloat(pkt->fixType, pkt->flags)) { val = GNSS_FIXVALUE_3D_FLOAT;
  } else if(GnssIs3dFixed(pkt->fixType, pkt->flags)) { val = GNSS_FIXVALUE_3D_FIXED;
  } else if(GnssIsTime(pkt->fixType, pkt->flags))    { val = GNSS_FIXVALUE_TIMEONLY;
  }

  return val;
}


static const char *
GnssGetFixValueText(int fixValue)
{
  const char    *ptr;

  switch(fixValue) {
  default:
  case  GNSS_FIXVALUE_NO_FIX:   ptr = gnssFixText_NoFix;      break;
  case  GNSS_FIXVALUE_2D:       ptr = gnssFixText_2dFix;      break;
  case  GNSS_FIXVALUE_3D:       ptr = gnssFixText_3dFix;      break;
  case  GNSS_FIXVALUE_3D_DGNSS: ptr = gnssFixText_3dFixDgnss; break;
  case  GNSS_FIXVALUE_3D_FLOAT: ptr = gnssFixText_3dFixFloat; break;
  case  GNSS_FIXVALUE_3D_FIXED: ptr = gnssFixText_3dFixFixed; break;
  case  GNSS_FIXVALUE_TIMEONLY: ptr = gnssFixText_TimeOnly; break;
  }

  return ptr;
}


static const char *
GnssGetFixTypeText(int fixType, int flags)
{
  const char    *ptr;

  switch(fixType & 7) {
  default:
  case  GNSS_TYPE_NOFIX: ptr = gnssFixText_NoFix;       break;
  case  GNSS_TYPE_2D: ptr = gnssFixText_2dFix;          break;
  case  GNSS_TYPE_3D:
    if(flags & 2) {               // flags.diffSoln (bit1)
      switch((flags >> 6) & 3) {  // flags.carrSoln (bit7,6)
      default:
      case        0: ptr = gnssFixText_3dFixDgnss; break;
      case        1: ptr = gnssFixText_3dFixFloat; break;
      case        2: ptr = gnssFixText_3dFixFixed; break;
      }
    } else {
      ptr = gnssFixText_3dFix;
    }
    break;
  case  GNSS_TYPE_TIME: ptr = gnssFixText_TimeOnly;     break;
  case  1: // no break
  case  4: ptr = gnssFixText_GnssDeadReckoning;         break;

  }

  return ptr;
}


static void
GnssDetectFixType(void)
{
  int         fixValue;
  fixValue = GnssGetFixTypeValue();

  if(gnss.fixValue != fixValue) {
    Serial.printf("# gnss: fix type=%d (%s)\n", fixValue, GnssGetFixValueText(fixValue));
    gnss.fixValue = fixValue;
  }
}


static void
GnssChangeBaseStation(void)
{
  int           re;
  int32_t       val;
  int64_t       lat, lon, hei, msl;

  if(!gnss.fBaseStation) {
    if(gnss.llhAverageCount >= CONFIG_GNSS_SWTICH_BASE_TIME) {
      gnss.fBaseStation = 1;

      lat = gnss.llhAverageLatitude  / gnss.llhAverageCount;
      lon = gnss.llhAverageLongitude / gnss.llhAverageCount;
      hei = gnss.llhAverageHeight    / gnss.llhAverageCount;
      msl = gnss.llhAverage_hMSL     / gnss.llhAverageCount;

      val = 1;          // 0: ECEF, 1:lat/lon/hei
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_POS_TYPE, val);
      Serial.printf("# gnss: TMODE_POS_TYPE = %d... %s\n", val, re?"done": "ng");

      val = lat/100LL;
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_LAT, val);
      Serial.printf("# gnss: TMODE_LAT = %ld... %s\n", val, re?"done": "ng");
      val = lat - val*100L;
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_LAT_HP, val);
      Serial.printf("# gnss: TMODE_LAT_HP = %ld... %s\n", val, re?"done": "ng");

      val = lon/100LL;
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_LON, val);
      Serial.printf("# gnss: TMODE_LON = %d... %s\n", val, re?"done": "ng");
      val = lon - val*100L;
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_LON_HP, val);
      Serial.printf("# gnss: TMODE_LON_HP = %d... %s\n", val, re?"done": "ng");

      val = hei/100LL;
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_HEIGHT, val);
      Serial.printf("# gnss: TMODE_HEIGHT = %d... %s\n", val, re?"done": "ng");
      val = hei - val*100L;
      re = gnss.dev->setVal32(UBLOX_CFG_TMODE_HEIGHT_HP, val);
      Serial.printf("# gnss: TMODE_HEIGHT_HP = %d... %s\n", val, re?"done": "ng");

      val = 2;
      re = gnss.dev->setVal32( UBLOX_CFG_TMODE_MODE, val);
      Serial.printf("# gnss: TIME_MODE = %d... %s\n", val, re?"done": "ng");

      SystemSetLed0(1);

      Serial.printf("# gnss: set base station mode lat:%lld lon:%lld hei:%lld msl:%lld\n",
                    lat, lon, hei, msl);

    }
  }

  return;
}


static void
GnssRecvRtcm(void)
{
  uint8_t       rtcm[512];
  int           num;
  int           len;

  len = gnss.dev->rtcmBufferAvailable();
  if(len > 0) {

    len = min(len, (uint16_t)sizeof(rtcm));
    len = gnss.dev->extractRTCMBufferData(rtcm, len);
    num = ((uint16_t)rtcm[3] << 4) | (rtcm[4] >> 4);

    if(num == 1005 || num == 1074) {
      LoraSend((const char *)rtcm, len);
    }

#if GNSS_DEBUG_SHOW_CLAS_RTCM
    Serial.printf("gnss: rtcm%4d(%3d)  %x %x %x %x %x %x\n",
                  num,
                  len, rtcm[0], rtcm[1], rtcm[2], rtcm[3], rtcm[4], rtcm[5], rtcm[6], rtcm[7]);
#endif
  }

  return;
}
