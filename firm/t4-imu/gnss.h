#ifndef _GNSS_H_
#define _GNSS_H_


enum debug_mode {
  GNSS_DEBUG_SHOW_PVT           = (1 << 0),
  GNSS_DEBUG_SHOW_TIME          = (1 << 1),
  GNSS_DEBUG_SHOW_HPPOSLLH      = (1 << 2),
  GNSS_DEBUG_SHOW_RTCM1005      = (1 << 3),
};


#define GNSS_MODULE_UNKNOWN             0
#define GNSS_MODULE_F9P                 1
#define GNSS_MODULE_X20P                2
#define GNSS_MODULE_F20P                3
#define GNSS_MODULE_TEXT_UNKNOWN        "UNKNOWN"
#define GNSS_MODULE_TEXT_F9P            "ZED-F9P"
#define GNSS_MODULE_TEXT_X20P           "ZED-X20P"
#define GNSS_MODULE_TEXT_F20P           "ZED-F20P"

void            GnssInit(void);
void            GnssLoop(void);
int             GnssGetTime(timespec *ptm);
void            GnssInterruptPps(void);
void            GnssSetDebugMode(uint32_t v, uint32_t mask);
void            GnssCommand(int ac, char *av[]);
int             GnssGetModuleType(void);


#ifdef  _GNSS_CPP_
static void     GnssInitModule(void);
static void     GnssInitModuleTmode(void);
static void     GnssInitModuleClas(void);
static void     GnssInitSetBaud(SFE_UBLOX_GNSS_SERIAL *dev, HardwareSerial *devSerial);
static void     GnssCallbackPvt(UBX_NAV_PVT_data_t *pData);
static void     GnssCallbackHpPosLLH(UBX_NAV_HPPOSLLH_data_t *pHpPos);
static void     GnssCallbackQzssL6(UBX_RXM_QZSSL6_message_data_t *msg);
static void     GnssCallbackRtcm1005(RTCM_1005_data_t *pRtcm);
static int      GnssGetFixTypeValue(void);
static const char *     GnssGetFixValueText(int fixValue);
static const char *     GnssGetFixTypeText(int fixType, int flags);
static void     GnssDetectFixType(void);
static void     GnssChangeBaseStation(void);
static void     GnssRecvRtcm(void);
#endif


#endif
