#include "messagedispatcher.h"

#include "messagedispatcher_e1b_el03c_legacyedr3_pcbv02.h"
#include "messagedispatcher_e1plus.h"
#include "messagedispatcher_e1plus_gen2_el03c_pcbv01.h"
#include "messagedispatcher_e1light.h"
#include "messagedispatcher_e1light_gen2_el03c_pcbv01.h"
#include "messagedispatcher_e1uln_gen2_el03c_pcbv06.h"
#include "messagedispatcher_e1uln_gen2_el03c_pcbv067_fwv03.h"
#include "messagedispatcher_e1hc.h"
#include "messagedispatcher_e1hc_gen2_el09a_pcbv01.h"
#include "messagedispatcher_e1uln.h"
#include "messagedispatcher_e1light_gen2_el03c_pcbulnv067.h"
#include "messagedispatcher_e1light_gen2_el03c_pcbulnv067_fwv03.h"
#include "messagedispatcher_e1_e4nbased.h"
#include "messagedispatcher_enpr.h"
#include "messagedispatcher_enpr_hc.h"
#include "messagedispatcher_enpr_hc_el06g_pcbv01_fwv01.h"
#include "messagedispatcher_enpr_el03c_pcbv03_fwv09.h"
#include "messagedispatcher_e2hc.h"
#include "messagedispatcher_e2uln_v01.h"
#include "messagedispatcher_e2qc_debug.h"
#include "messagedispatcher_e4n.h"
#include "messagedispatcher_e4n_fwv01.h"
#include "messagedispatcher_e4n_inputsync.h"
#include "messagedispatcher_e4e.h"
#include "messagedispatcher_e4qc01a.h"
#include "messagedispatcher_e16fastpulses.h"
#include "messagedispatcher_e16n.h"
#include "messagedispatcher_e16n_ramps.h"
#include "messagedispatcher_e16n_el08a.h"
#include "messagedispatcher_e16n_el08b_fwv02.h"
#include "messagedispatcher_e16e.h"
#include "messagedispatcher_e16hc.h"
#include "messagedispatcher_e16hc_cdb.h"
#include "messagedispatcher_e16hc_cdb_fwv02.h"
#include "messagedispatcher_e16hc_cdb_fwv03.h"
#include "messagedispatcher_e16eth.h"
#include "messagedispatcher_e16e_el08b_fwv01.h"
#include "messagedispatcher_el03ce_char.h"
#include "messagedispatcher_el06b.h"
#include "messagedispatcher_el06c.h"
#include "messagedispatcher_el06d_el06e.h"
#include "messagedispatcher_el06f.h"
#include "messagedispatcher_el09a_tb.h"
#include "messagedispatcher_el08b_tb.h"
#include "messagedispatcher_el10a_tb.h"
#include "messagedispatcher_fake_enpr.h"
#include "messagedispatcher_fake_enpr_hc.h"
#include "messagedispatcher_fake_e16n.h"
#include "messagedispatcher_fake_e16fastpulses.h"
#include "utils.h"
#include "ftd2xxwrapper.h"
#include "commandcoder.h"

#include <ctime>
#include <thread>
#include <math.h>
#include <random>
#include <algorithm>
#if defined(_WIN32) && !defined(_MSC_VER)
#include <unistd.h>
#endif

using namespace std;
#ifndef ER4COMMLIB_LABVIEW_WRAPPER
using namespace er4CommLib;
#endif

static const vector <vector <uint32_t>> deviceTupleMapping = {
    {DeviceVersionE1, DeviceSubversionE1bEL03C_PCBV02, 2, DeviceE1bEL03c_PCBV02EDR3},                               //    9,  1,  2 : e1b EL03c chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1bEL03C, 6, DeviceE1bEL03cEDR3},                                             //    9,  2,  6 : e1b EL03c chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1LightEL03C, 2, DeviceE1LightEL03cEDR3},                                     //    9,  4,  2 : e1Light EL03c chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1PlusEL03C, 6, DeviceE1PlusEL03cEDR3},                                       //    9,  5,  6 : e1+ EL03c chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1HcEL03C, 7, DeviceE1HcEL03cEDR3},                                           //    9,  6,  7 : e1HC EL03c chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1LightEL03F, 1, DeviceE1LightEL03fEDR3},                                     //    9,  7,  1 : e1Light EL03f chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1LightEL03F, 2, DeviceE1LightEL03fEDR3},                                     //    9,  7,  2 : e1Light EL03f chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1PlusEL03F, 1, DeviceE1PlusEL03fEDR3},                                       //    9,  8,  1 : e1+ EL03f chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1PlusEL03F, 2, DeviceE1PlusEL03fEDR3},                                       //    9,  8,  2 : e1+ EL03f chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1PlusEL03F, 3, DeviceE1PlusEL03f},                                           //    9,  8,  3 : e1+ EL03f chip
    {DeviceVersionE1, DeviceSubversionE1HcEL03F, 1, DeviceE1HcEL03fEDR3},                                           //    9,  9,  1 : e1HC EL03f chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1ULN, 129, DeviceE1ULN_V01},                                                 //    9, 10,129 : e1ULN prototype with eNPR PCB
    {DeviceVersionE1, DeviceSubversionE1ULN, 3, DeviceE1ULNGen2EL03c_PCBV067_FWV03},                                //    9, 10,  3 : e1ULN prototype with eNPR PCB and sine waves
    {DeviceVersionE1, DeviceSubversionE1LightGen2EL03cPCBV01, 1, DeviceE1LightGen2EL03c_PCBV01},                    //    9, 11,  1 : e1 Light based on e1LightPlus PCB V01
    {DeviceVersionE1, DeviceSubversionE1PlusGen2EL03cPCBV01, 1, DeviceE1PlusGen2EL03c_PCBV01},                      //    9, 12,  1 : e1 Plus based on e1LightPlus PCB V01
    {DeviceVersionE1, DeviceSubversionE1ULNGen2EL03cPCBV06, 2, DeviceE1ULNGen2EL03c_PCBV06},                        //    9, 13,  2 : e1ULN PCB V06
    {DeviceVersionE1, DeviceSubversionE1ULNGen2EL03cPCBV06, 3, DeviceE1ULNGen2EL03c_PCBV067_FWV03},                 //    9, 13,  3 : e1ULN PCB V06 with sine waves
    {DeviceVersionE1, DeviceSubversionE1HcGen2EL09aPCBV01, 1, DeviceE1HcGen2EL09a_PCBV01},                          //    9, 14,  1 : e1HC EL09a chip
    {DeviceVersionE1, DeviceSubversionE1LightEL03FXC3S500E, 2, DeviceE1LightEL03fEDR3},                             //    9, 15,  2 : e1Light EL03f chip (Legacy version for EDR3)
    {DeviceVersionE1, DeviceSubversionE1LightGen2EL03cPCBULNGen2V067, 2, DeviceE1LightGen2EL03c_PCBULNV067},        //    9, 16,  2 : e1 Light based on e1ULN PCB V06
    {DeviceVersionE1, DeviceSubversionE1LightGen2EL03cPCBULNGen2V067, 3, DeviceE1LightGen2EL03c_PCBULNV067_FWV03},  //    9, 16,  2 : e1 Light based on e1ULN PCB V06 with sine waves
    {DeviceVersionENPR, DeviceSubversionENPR, 4, DeviceENPREDR3_V03},                                               //    8,  2,  4 : eNPR (Legacy version for EDR3)
    {DeviceVersionENPR, DeviceSubversionENPR, 8, DeviceENPREDR3_V04},                                               //    8,  2,  8 : eNPR (Legacy version for EDR3)
    {DeviceVersionENPR, DeviceSubversionENPR, 9, DeviceENPR_EL03C_PCBV03_FWV09},                                    //    8,  2,  9 : eNPR with sine waves
    {DeviceVersionENPR, DeviceSubversionENPR, 129, DeviceENPR},                                                     //    8,  2,129 : eNPR
    {DeviceVersionENPR, DeviceSubversionENPRHC, 129, DeviceENPRHC_V01},                                             //    8,  8,129 : eNPR-HC
    {DeviceVersionENPR, DeviceSubversionENPRHC, 130, DeviceENPRHC_V02},                                             //    8,  8,130 : eNPR-HC with 200ksps option
    {DeviceVersionENPR, DeviceSubversionE2QcDebug, 130, DeviceE2QcDebug},                                           //    8, 10,130 : eNPR debug device for chip QC01a
    {DeviceVersionENPR, DeviceSubversionE2QcDebug, 131, DeviceE2QcDebug},                                           //    8, 10,131 : eNPR debug device for chip QC01a
    {DeviceVersionENPR, DeviceSubversionE2QcDebug, 132, DeviceE2QcDebug},                                           //    8, 10,132 : eNPR debug device for chip QC01a
    {DeviceVersionENPR, DeviceSubversionE2QcDebugIntVcm, 130, DeviceE2QcDebugIntVcm},                               //    8, 11,130 : eNPR debug device for chip QC01a with Vcm internally generated by core 1
    {DeviceVersionENPR, DeviceSubversionE2QcDebugIntVcm, 131, DeviceE2QcDebugIntVcm},                               //    8, 11,131 : eNPR debug device for chip QC01a with Vcm internally generated by core 1
    {DeviceVersionENPR, DeviceSubversionE2QcDebugIntVcm, 132, DeviceE2QcDebugIntVcm},                               //    8, 11,132 : eNPR debug device for chip QC01a with Vcm internally generated by core 1
    {DeviceVersionENPR, DeviceSubversionENPRHcEL06g, 1, DeviceENPRHC_EL06g_FWV01},                                  //    8, 12,  1 : eNPR-HC with El06g
    {DeviceVersionE4, DeviceSubversionE4n, 10, DeviceE4nEDR3_V04},                                                  //    4,  3, 10 : e4n with old ramp protocols (Legacy version for EDR3)
    {DeviceVersionE4, DeviceSubversionE4n, 11, DeviceE4nEDR3_V04},                                                  //    4,  3, 11 : e4n with old ramp protocols (Legacy version for EDR3)
    {DeviceVersionE4, DeviceSubversionE4n, 15, DeviceE4nEDR3_V05},                                                  //    4,  3, 15 : e4n (Legacy version for EDR3)
    {DeviceVersionE4, DeviceSubversionE4n, 129, DeviceE4n_V01},                                                     //    4,  3,129 : e4n
    {DeviceVersionE4, DeviceSubversionE4n, 1, DeviceE4n_FWV01},                                                     //    4,  3,  1 : e4n with digital offset compensation autostop
    {DeviceVersionE4, DeviceSubversionE4e, 15, DeviceE4eEDR3_V05},                                                  //    4,  8, 15 : e4 Elements (Legacy version for EDR3)
    {DeviceVersionE4, DeviceSubversionE4e, 129, DeviceE4e_V01},                                                     //    4,  8,129 : e4 Elements version
    {DeviceVersionE4, DeviceSubversionE4nQc01a, 129, DeviceE4nQC01a_V01},                                           //    4,  9,129 : e4n with QC01a
    {DeviceVersionE4, DeviceSubversionE4nQc01a, 130, DeviceE4nQC01a_V02},                                           //    4,  9,130 : e4n with QC01a and only 5nA range
    {DeviceVersionE4, DeviceSubversionE4nQc01a_PCBV02, 129, DeviceE4nQC01a_V01},                                    //    4, 10,129 : e4n with QC01a
    {DeviceVersionE4, DeviceSubversionE4nQc01a_PCBV02, 130, DeviceE4nQC01a_V02},                                    //    4, 10,130 : e4n with QC01a and only 5nA range
    {DeviceVersionE16, DeviceSubversionE16FastPulses, 129, DeviceE16FastPulses_V01},                                //    3,  4,129 : e16n customized for fast pulses
    {DeviceVersionE16, DeviceSubversionE16FastPulses, 130, DeviceE16FastPulses_V02},                                //    3,  4,130 : e16n customized for fast pulse trains
    {DeviceVersionE16, DeviceSubversionE16FastPulses, 131, DeviceE16FastPulses_V02},                                //    3,  4,131 : e16n customized for fast pulse trains
    {DeviceVersionE16, DeviceSubversionE16FastPulses, 4, DeviceE16FastPulsesEDR3},                                  //    3,  4,  4 : e16n customized for fast pulses (Legacy version for EDR3)
    {DeviceVersionE16, DeviceSubversionE16n, 135, DeviceE16n},                                                      //    3,  5,135 : e16n TC
    {DeviceVersionE16, DeviceSubversionE16n, 136, DeviceE16n},                                                      //    3,  5,136 : e16n TC
    {DeviceVersionE16, DeviceSubversionE16e, 11, DeviceE16eEDR3},                                                   //    3,  8, 11 : e16e (Legacy version for EDR3)
    {DeviceVersionE16, DeviceSubversionE16e1L, 12, DeviceE16eEDR3},                                                 //    3, 13, 12 : e16e (Legacy version for EDR3)
    {DeviceVersionE16, DeviceSubversionE16eArtix7PCBV01, 129, DeviceE16eArtix7PCBV01},                              //    3, 12,129 : e16e Artix7 PCB
    {DeviceVersionE16, DeviceSubversionE16eArtix7PCBV01, 130, DeviceE16eArtix7PCBV01},                              //    3, 12,130 : e16e Artix7 PCB V01
    {DeviceVersionE16, DeviceSubversionE16eArtix7PCBV01, 1, DeviceE16eArtix7PCB_fwV01},                             //    3, 12,  1 : e16e Artix7 PCB V01
    {DeviceVersionE16, DeviceSubversionE16eth, 4, DeviceE16ETHEDR3},                                                //    3,  9,  4 : e16eth (Legacy Version for EDR3)
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV00_EL06de, 4, DeviceE16HC_PCB_V00_V01},                            //    3, 10,  4 : e16HC No voltage amplifier
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV00_EL06de, 132, DeviceE16HC_PCB_V00_V01},                          //    3, 10,132 : e16HC No voltage amplifier
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV00_EL06de, 5, DeviceE16HC_PCB_V00_V02},                            //    3, 10,  5 : e16HC No DAC readout
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV00_EL06de, 133, DeviceE16HC_PCB_V00_V02},                          //    3, 10,133 : e16HC No DAC readout
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV00_EL06de, 134, DeviceE16HC_PCB_V00_V03},                          //    3, 10,134 : e16HC No DAC readout, with 16 voltage offset channels
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV01_EL06de, 6, DeviceE16HC_PCB_V00_V02},                            //    3, 11,  6 : e16HC No DAC readout
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV01_EL06de, 129, DeviceE16HC_PCB_V00_V02},                          //    3, 11,129 : e16HC No DAC readout
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV01_EL06de, 7, DeviceE16HC_PCB_V01_V01},                            //    3, 11,  7 : e16HC with EL06de
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV01_EL06de, 130, DeviceE16HC_PCB_V01_V01},                          //    3, 11,130 : e16HC with EL06de
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV01_EL06f, 129, DeviceE16HC_PCB_V01_EL06f_V01},                     //    3, 14,129 : e16HC with EL06f
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV02_EL06f, 129, DeviceE16HC_PCB_V01_EL06f_V01},                     //    3, 15,129 : e16HC with EL06f
    {DeviceVersionE16, DeviceSubversionE16nEL08a, 1, DeviceE16nEL08a},                                              //    3, 16,  1 : e16n with EL08a
    {DeviceVersionE16, DeviceSubversionE16nEL08a, 2, DeviceE16nEL08b_FWV02},                                        //    3, 16,  2 : e16n with EL08b
    {DeviceVersionE16, DeviceSubversionE16HC_PCBV02_EL06de, 130, DeviceE16HC_PCB_V01_V01},                          //    3, 17,130 : e16HC with EL06de
    {DeviceVersionE16, DeviceSubversionE16eArtix7PCB_V01_EL08b, 1, DeviceE16eArtix7PCB_V01_EL08b},                  //    3, 18,  1 : e16e EL08b
    {11, DeviceSubversionE2HC, 130, DeviceE2HC_V01},                                                                //   11,  1,130 : e2HC SR up to 50kHz /*! \todo FCON da eliminare, 11 è la versione del 10MHz. Dovrebbe esserci un solo device che la usa e2HC0024 */
    {DeviceVersionE2, DeviceSubversionE2HC, 130, DeviceE2HC_V01},                                                   //   12,  1,130 : e2HC SR up to 50kHz
    {DeviceVersionE2, DeviceSubversionE2HC, 131, DeviceE2HC_V02},                                                   //   12,  1,131 : e2HC
    {DeviceVersionE2, DeviceSubversionE2HC_EL06g, 1, DeviceE2HC_V02},                                               //   12,  2,  1 : e2HC with EL06g ASIC
    {DeviceVersionTestBoard, DeviceSubversionTestBoardDlp, 4, DeviceEL03ceChar},                                    //    6,  3,  4 : characterizer EL03ce
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL06b, 5, TestboardEL06b},                                    //    6,  5,  5 : testboard EL06b
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL06c, 5, TestboardEL06c},                                    //    6,  6,  5 : testboard EL06c
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL06d, 13, TestboardEL06dEL06e},                              //    6,  7, 13 : testboard EL06d
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL06e, 13, TestboardEL06dEL06e},                              //    6,  8, 13 : testboard EL06e
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL06f, 1, TestboardEL06f},                                    //    6, 12,  1 : testboard EL06f
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL09a_PCBV01, 1, TestboardEL09a},                             //    6, 16,  1 : testboard EL09a
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL08b_PCBV01, 1, TestboardEL08b},                             //    6, 22,  1 : testboard EL08b
    {DeviceVersionTestBoard, DeviceSubversionTestBoardEL10a_PCBV01, 1, TestboardEL10a},                             //    6, 27,  1 : testboard EL10a
    {DeviceVersionPrototype, DeviceSubversionProtoE1E4nBased, 10, DeviceE1E4nBased},                                //  254,  1, 10 : e4n with only one channel
    {DeviceVersionPrototype, DeviceSubversionProtoE16HcCdb, 1, DeviceE16HCCdb},                                     //  254,  4,  1 : e16HC for CDB
    {DeviceVersionPrototype, DeviceSubversionProtoE16HcCdb, 2, DeviceE16HCCdb_FW02},                                //  254,  4,  2 : e16HC for CDB
    {DeviceVersionPrototype, DeviceSubversionProtoE16HcCdb, 3, DeviceE16HCCdb_FW03},                                //  254,  4,  3 : e16HC for CDB
    {DeviceVersionPrototype, DeviceSubversionProtoE2HCExtAdc, 1, DeviceE2HCExtAdc},                                 //  254, 14,  1 : e2HC with external ADC
    {DeviceVersionPrototype, DeviceSubversionProtoE2HCExtAdc, 129, DeviceE2HCExtAdc},                               //  254, 14,129 : e2HC with external ADC
    {DeviceVersionPrototype, DeviceSubversionProtoE2HCIntAdc, 1, DeviceE2HCIntAdc_V01},                             //  254, 15,  1 : e2HC with internal (delta-sigma) ADC
    {DeviceVersionPrototype, DeviceSubversionProtoE2HCIntAdc, 129, DeviceE2HCIntAdc_V01},                           //  254, 15,129 : e2HC with internal (delta-sigma) ADC up to 50kHz sampling rate
    {DeviceVersionPrototype, DeviceSubversionProtoE2HCIntAdc, 131, DeviceE2HCIntAdc_V02},                           //  254, 15,131 : e2HC with internal (delta-sigma) ADC
    {DeviceVersionPrototype, DeviceSubversionProtoENPRFairyLight, 129, DeviceENPRFairyLight_V01},                   //  254, 16,129 : eNPR prototype for Fairy Light project with DAC ext control and only ULN mode.
    {DeviceVersionPrototype, DeviceSubversionProtoENPRFairyLight, 130, DeviceENPRFairyLight_V02},                   //  254, 16,130 : eNPR prototype for Fairy Light project without DAC ext control and both ULN and LN modes
    {DeviceVersionPrototype, DeviceSubversionProtoENPR2Channels, 129, DeviceENPR2Channels_V01},                     //  254, 17,129 : eNPR prototype with 2 channels and sinusoidal waveforms
    {DeviceVersionPrototype, DeviceSubversionProtoENPR2Channels, 130, DeviceENPR2Channels_V02},                     //  254, 17,130 : eNPR prototype with 2 channels with independent current ranges and sinusoidal waveforms
    {DeviceVersionPrototype, DeviceSubversionProtoENPR2Channels, 131, DeviceENPR2Channels_V01_vcm},                 //  254, 17,131 : eNPR prototype with 2 channels and sinusoidal waveforms with controllable Vcm force
    {DeviceVersionPrototype, DeviceSubversionProtoOrbitMiniSineWave, 1, DeviceOrbitMiniSineAndTriggerIn},           //  254, 18,  1 : e4n prototype with additional protocols that resemble the standard ones with an additive sinusoid and with input trigger
    {DeviceVersionPrototype, DeviceSubversionProtoOrbitMiniSineWave, 2, DeviceOrbitMiniSineAndTriggerIn_FwV02},     //  254, 18,  2 : e4n prototype with additional protocols that resemble the standard ones with an additive sinusoid and with input trigger
    {DeviceVersionPrototype, DeviceSubversionProtoE16nSineWave, 130, DeviceE16nSine_V02},                           //  254, 19,130 : e16n TC prototype with additional protocols that resemble the standard ones with an additive sinusoid
    {DeviceVersionPrototype, DeviceSubversionProtoENPRNanopipette, 129, DeviceENPRNanopipette_V01},                 //  254, 20,129 : eNPR prototype with 2 channels with independent current ranges and PWM control
    {DeviceVersionPrototype, DeviceSubversionProtoProtoE1ULN, 129, DeviceE1ULN_V01},                                //  254, 21,129 : e1ULN prototype with eNPR PCB
    {DeviceVersionPrototype, DeviceSubversionProtoE4TtlPulseTrain, 129, DeviceE4TtlPulseTrain_V01},                 //  254, 22,129 : e4 customized with ttl pulse train
    {DeviceVersionPrototype, DeviceSubversionProtoE4TtlPulseTrain, 130, DeviceE4TtlPulseTrain_V01},                 //  254, 22,130 : e4 customized with ttl pulse train
    {DeviceVersionPrototype, DeviceSubversionProtoProtoE1ULNSplitted, 129, DeviceE1ULN_V01},                        //  254, 23,129 : e1ULN prototype with splitted PCB
    {DeviceVersionPrototype, DeviceSubversionProtoE2Uln, 129, DeviceE2Uln_V01},                                     //  254, 24,129 : e4 that returns 2 current channels measured in ULN mode
    {DeviceVersionPrototype, DeviceSubversionProtoE16nRamps, 129, DeviceE16nRamps_V01},                             //  254, 27,129 : e16n prototype that can apply ramps on single channels
    {DeviceVersionDemo, DeviceSubversionEnprDemo, 129, DeviceFakeENPR}
};

/********************************************************************************************\
 *                                                                                          *
 *                                 MessageDispatcher                                        *
 *                                                                                          *
\********************************************************************************************/

/*****************\
 *  Ctor / Dtor  *
\*****************/

MessageDispatcher::MessageDispatcher(string deviceId) :
    deviceId(deviceId) {

    /*! Raw data filter */
    rawDataFilterCutoffFrequencyRange.step = 0.1;
    rawDataFilterCutoffFrequencyRange.min = 0.0;
    rawDataFilterCutoffFrequencyRange.max = 100.0;
    rawDataFilterCutoffFrequencyRange.prefix = UnitPfxKilo;
    rawDataFilterCutoffFrequencyRange.unit = "Hz";

    rawDataFilterCutoffFrequencyDefault.value = 30.0;
    rawDataFilterCutoffFrequencyDefault.prefix = UnitPfxKilo;
    rawDataFilterCutoffFrequencyDefault.unit = "Hz";
    rawDataFilterCutoffFrequency = rawDataFilterCutoffFrequencyDefault;

    cFastCompensationOptions.clear();
    cFastCompensationControl.implemented = false;

    /*! Initialize protocols parameters empty */
    protocolVoltagesNum = 0;
    protocolVoltageNames.resize(protocolVoltagesNum);
    protocolVoltageRanges.resize(protocolVoltagesNum);
    protocolVoltageDefault.resize(protocolVoltagesNum);
    selectedProtocolVoltage.resize(protocolVoltagesNum);
    protocolVoltageCoders.resize(protocolVoltagesNum);

    protocolTimesNum = 0;
    protocolTimeNames.resize(protocolTimesNum);
    protocolTimeRanges.resize(protocolTimesNum);
    protocolTimeDefault.resize(protocolTimesNum);
    selectedProtocolTime.resize(protocolTimesNum);
    protocolTimeCoders.resize(protocolTimesNum);

    protocolSlopesNum = 0;
    protocolSlopeNames.resize(protocolSlopesNum);
    protocolSlopeRanges.resize(protocolSlopesNum);
    protocolSlopeDefault.resize(protocolSlopesNum);
    selectedProtocolSlope.resize(protocolSlopesNum);
    protocolSlopeCoders.resize(protocolSlopesNum);

    protocolFrequenciesNum = 0;
    protocolFrequencyNames.resize(protocolFrequenciesNum);
    protocolFrequencyRanges.resize(protocolFrequenciesNum);
    protocolFrequencyDefault.resize(protocolFrequenciesNum);
    selectedProtocolFrequency.resize(protocolFrequenciesNum);
    protocolFrequencyCoders.resize(protocolFrequenciesNum);

    protocolAdimensionalsNum = 0;
    protocolAdimensionalNames.resize(protocolAdimensionalsNum);
    protocolAdimensionalRanges.resize(protocolAdimensionalsNum);
    protocolAdimensionalDefault.resize(protocolAdimensionalsNum);
    selectedProtocolAdimensional.resize(protocolAdimensionalsNum);
    protocolAdimensionalCoders.resize(protocolAdimensionalsNum);

    customFlagsNames.resize(customFlagsNum);
    customFlagsCoders.resize(customFlagsNum);

    customTriggersNames.resize(customTriggersNum);
    customTriggersCoders.resize(customTriggersNum);
}

MessageDispatcher::~MessageDispatcher() {
    this->disconnectDevice();
}

/************************\
 *  Connection methods  *
\************************/

ErrorCodes_t MessageDispatcher::detectDevices(
        vector <string> &deviceIds) {
    /*! Gets number of devices */
    DWORD numDevs;
    bool devCountOk = Ftd2xxWrapper::getDeviceCount(numDevs);
    if (!devCountOk) {
        return ErrorListDeviceFailed;
    }
    else if (numDevs < 2) {
        /*! Each device has 2 channels */
        deviceIds.clear();
        return ErrorNoDeviceFound;
    }

    vector <string> deviceIdsTemp;
    deviceIds.clear();
    deviceIdsTemp.clear();
    string deviceName;

    /*! Lists all serial numbers */
    for (uint32_t i = 0; i < numDevs; i++) {
        deviceName = Ftd2xxWrapper::getDeviceSerial(i, true);
        if (find(deviceIdsTemp.begin(), deviceIdsTemp.end(), deviceName) == deviceIdsTemp.end()) {
            /*! Devices with an open channel are detected wrongly and their name is an empty string */
            if (deviceName.size() > 0) {
                /*! If this device has been found for the first time put it in the temporary list */
                deviceIdsTemp.push_back(deviceName);
            }
        }
        else {
            /*! Devices with an open channel are detected wrongly and their name is an empty string */
            if (deviceName.size() > 0) {
                /*! If this device has been already been found both channels A and B are detected, so add it in the output list */
                deviceIds.push_back(deviceName);
            }
        }
    }
    std::sort(deviceIds.begin(), deviceIds.end());

    return Success;
}

ErrorCodes_t MessageDispatcher::connectDevice(std::string deviceId, MessageDispatcher *&messageDispatcher) {
    ErrorCodes_t ret = Success;
    /*! Initializes eeprom */
    /*! \todo FCON questa info dovrà essere appresa dal device detector e condivisa qui dal metodo connect */
    FtdiEepromId_t ftdiEepromId = FtdiEepromId56;
    if (deviceId == "eNPR Demo") {
        ftdiEepromId = FtdiEepromIdDemo;
    }

    /*! ftdiEeprom is deleted by the messageDispatcher if one is created successfully */
    FtdiEeprom * ftdiEeprom = nullptr;
    switch (ftdiEepromId) {
    case FtdiEepromId56:
        ftdiEeprom = new FtdiEeprom56(deviceId);
        break;

    case FtdiEepromIdDemo:
        ftdiEeprom = new FtdiEepromDemo(deviceId);
        break;
    }

    DeviceTuple_t deviceTuple = ftdiEeprom->getDeviceTuple();
    DeviceTypes_t deviceType;

    ret = MessageDispatcher::getDeviceType(deviceTuple, deviceType);
    if (ret != Success) {
        if (ftdiEeprom != nullptr) {
            delete ftdiEeprom;
        }
        return ErrorDeviceTypeNotRecognized;
    }

    switch (deviceType) {
    case DeviceE1bEL03c_PCBV02EDR3:
        messageDispatcher = new MessageDispatcher_e1b_El03c_LegacyEdr3_PCBV02_FWV02(deviceId);
        break;

    case DeviceE1bEL03cEDR3:
        messageDispatcher = new MessageDispatcher_e1Plus_El03f_LegacyEdr3_V00(deviceId);
        break;

    case DeviceE1LightEL03cEDR3:
        messageDispatcher = new MessageDispatcher_e1Light_El03c_LegacyEdr3_V01(deviceId);
        break;

    case DeviceE1PlusEL03cEDR3:
        messageDispatcher = new MessageDispatcher_e1Plus_El03f_LegacyEdr3_V00(deviceId);
        break;

    case DeviceE1HcEL03cEDR3:
        messageDispatcher = new MessageDispatcher_e1Hc_El03c_LegacyEdr3_V00(deviceId);
        break;

    case DeviceE1LightEL03fEDR3:
        messageDispatcher = new MessageDispatcher_e1Light_El03f_LegacyEdr3_V01(deviceId);
        break;

    case DeviceE1PlusEL03fEDR3:
        messageDispatcher = new MessageDispatcher_e1Plus_El03f_LegacyEdr3_V00(deviceId);
        break;

    case DeviceE1PlusEL03f:
        messageDispatcher = new MessageDispatcher_e1Plus_EL03f_FWV03(deviceId);
        break;

    case DeviceE1HcEL03fEDR3:
        messageDispatcher = new MessageDispatcher_e1Hc_El03f_LegacyEdr3_V00(deviceId);
        break;

    case DeviceE1HcGen2EL09a_PCBV01:
        messageDispatcher = new MessageDispatcher_e1HC_Gen2_EL09a_PCBV01(deviceId);
        break;

    case DeviceE1ULN_V01:
        messageDispatcher = new MessageDispatcher_e1ULN_V01(deviceId);
        break;

    case DeviceE1LightGen2EL03c_PCBV01:
        messageDispatcher = new MessageDispatcher_e1Light_Gen2_EL03c_PCBV01(deviceId);
        break;

    case DeviceE1PlusGen2EL03c_PCBV01:
        messageDispatcher = new MessageDispatcher_e1Plus_Gen2_EL03c_PCBV01(deviceId);
        break;

    case DeviceE1ULNGen2EL03c_PCBV06:
        messageDispatcher = new MessageDispatcher_e1ULN_Gen2_EL03c_PCBV06(deviceId);
        break;

    case DeviceE1ULNGen2EL03c_PCBV067_FWV03:
        messageDispatcher = new MessageDispatcher_e1ULN_Gen2_EL03c_PCBV067_FWV03(deviceId);
        break;

    case DeviceE1LightGen2EL03c_PCBULNV067:
        messageDispatcher = new MessageDispatcher_e1Light_Gen2_EL03c_PCBULNV067(deviceId);
        break;

    case DeviceE1LightGen2EL03c_PCBULNV067_FWV03:
        messageDispatcher = new MessageDispatcher_e1Light_Gen2_EL03c_PCBULNV067_FWV03(deviceId);
        break;

    case DeviceENPREDR3_V03:
        messageDispatcher = new MessageDispatcher_eNPR_LegacyEdr3_V03(deviceId);
        break;

    case DeviceENPREDR3_V04:
        messageDispatcher = new MessageDispatcher_eNPR_LegacyEdr3_V04(deviceId);
        break;

    case DeviceENPR_EL03C_PCBV03_FWV09:
        messageDispatcher = new MessageDispatcher_eNPR_EL03c_PCBV03_FWV09(deviceId);
        break;

    case DeviceENPR:
        messageDispatcher = new MessageDispatcher_eNPR(deviceId);
        break;

    case DeviceENPRHC_V01:
        messageDispatcher = new MessageDispatcher_eNPR_HC_V01(deviceId);
        break;

    case DeviceENPRHC_V02:
        messageDispatcher = new MessageDispatcher_eNPR_HC_V02(deviceId);
        break;

    case DeviceENPRHC_EL06g_FWV01:
        messageDispatcher = new MessageDispatcher_eNPR_HC_EL06g_PCBV01_FWV01(deviceId);
        break;

    case DeviceE2QcDebug:
        messageDispatcher = new MessageDispatcher_e2qc_debug(deviceId);
        break;

    case DeviceE2QcDebugIntVcm:
        messageDispatcher = new MessageDispatcher_e2qc_debug_interval_vcm(deviceId);
        break;

    case DeviceE4nEDR3_V04:
        messageDispatcher = new MessageDispatcher_e4n_El03c_LegacyEdr3_V04(deviceId);
        break;

    case DeviceE4nEDR3_V05:
        messageDispatcher = new MessageDispatcher_e4n_El03c_LegacyEdr3_V05(deviceId);
        break;

    case DeviceE4eEDR3_V05:
        messageDispatcher = new MessageDispatcher_e4e_El03c_LegacyEdr3_V05(deviceId);
        break;

    case DeviceE4n_V01:
        messageDispatcher = new MessageDispatcher_e4n_V01(deviceId);
        break;

    case DeviceE4n_FWV01:
        messageDispatcher = new MessageDispatcher_e4n_FWV01(deviceId);
        break;

    case DeviceE4e_V01:
        messageDispatcher = new MessageDispatcher_e4e_V01(deviceId);
        break;

    case DeviceE4nQC01a_V01:
        messageDispatcher = new MessageDispatcher_e4qc01a_V01(deviceId);
        break;

    case DeviceE4nQC01a_V02:
        messageDispatcher = new MessageDispatcher_e4qc01a_V02(deviceId);
        break;

    case DeviceE16eEDR3:
        messageDispatcher = new MessageDispatcher_e16e_LegacyEdr3_V00(deviceId);
        break;

    case DeviceE16eArtix7PCBV01:
        messageDispatcher = new MessageDispatcher_e16e_Artix7_PCBV01_V01(deviceId);
        break;

    case DeviceE16eArtix7PCB_fwV01:
        messageDispatcher = new MessageDispatcher_e16e_Artix7_PCBV01_fwV01(deviceId);
        break;

    case DeviceE16FastPulses_V01:
        messageDispatcher = new MessageDispatcher_e16FastPulses_V01(deviceId);
        break;

    case DeviceE16FastPulses_V02:
        messageDispatcher = new MessageDispatcher_e16FastPulses_V02(deviceId);
        break;

    case DeviceE16FastPulsesEDR3:
        messageDispatcher = new MessageDispatcher_e16FastPulses_LegacyEdr3_V03(deviceId);
        break;

    case DeviceE16n:
        messageDispatcher = new MessageDispatcher_e16n_V01(deviceId);
        break;

    case DeviceE16ETHEDR3:
        messageDispatcher = new MessageDispatcher_e16ETH_LegacyEdr3_V01(deviceId);
        break;

    case DeviceE16HC_PCB_V00_V01:
        messageDispatcher = new MessageDispatcher_e16HC_PCBV00_V01(deviceId);
        break;

    case DeviceE16HC_PCB_V00_V02:
        messageDispatcher = new MessageDispatcher_e16HC_PCBV00_V02(deviceId);
        break;

    case DeviceE16HC_PCB_V00_V03:
        messageDispatcher = new MessageDispatcher_e16HC_PCBV00_V03(deviceId);
        break;

    case DeviceE16HC_PCB_V01_V01:
        messageDispatcher = new MessageDispatcher_e16HC_PCBV01_V01(deviceId);
        break;

    case DeviceE16eArtix7PCB_V01_EL08b:
        messageDispatcher = new MessageDispatcher_e16e_Artix7_PCBV01_EL08b_fwV01(deviceId);
        break;

    case DeviceE16HC_PCB_V01_EL06f_V01:
        messageDispatcher = new MessageDispatcher_e16HC_PCBV01_EL06f_V01(deviceId);
        break;

    case DeviceE16nEL08a:
        messageDispatcher = new MessageDispatcher_e16n_EL08a_V01(deviceId);
        break;

    case DeviceE16nEL08b_FWV02:
        messageDispatcher = new MessageDispatcher_e16n_EL08b_FWV02(deviceId);
        break;

    case DeviceE2HC_V01:
        messageDispatcher = new MessageDispatcher_e2HC_V01(deviceId);
        break;

    case DeviceE2HC_V02:
        messageDispatcher = new MessageDispatcher_e2HC_V02(deviceId);
        break;

    case DeviceEL03ceChar:
        messageDispatcher = new MessageDispatcher_EL03ce_Char_LegacyEdr3(deviceId);
        break;

    case TestboardEL06b:
        messageDispatcher = new MessageDispatcher_EL06b(deviceId);
        break;

    case TestboardEL06c:
        messageDispatcher = new MessageDispatcher_EL06c(deviceId);
        break;

    case TestboardEL06dEL06e:
        messageDispatcher = new MessageDispatcher_EL06d_EL06e(deviceId);
        break;

    case TestboardEL06f:
        messageDispatcher = new MessageDispatcher_EL06f(deviceId);
        break;

    case TestboardEL09a:
        messageDispatcher = new MessageDispatcher_EL09a_TB(deviceId);
        break;

    case TestboardEL08b:
        messageDispatcher = new MessageDispatcher_EL08b_TB(deviceId);
        break;

    case TestboardEL10a:
        messageDispatcher = new MessageDispatcher_EL10a_TB(deviceId);
        break;

    case DeviceE1E4nBased:
        messageDispatcher = new MessageDispatcher_e1_e4nBased_V01(deviceId);
        break;

    case DeviceE2HCExtAdc:
        messageDispatcher = new MessageDispatcher_e2HC_V00(deviceId);
        break;

    case DeviceE16HCCdb:
        messageDispatcher = new MessageDispatcher_e16HC_CDB_PCBV01_V01(deviceId);
        break;

    case DeviceE16HCCdb_FW02:
        messageDispatcher = new MessageDispatcher_e16HC_CDB_PCBV01_FWV02(deviceId);
        break;

    case DeviceE16HCCdb_FW03:
        messageDispatcher = new MessageDispatcher_e16HC_CDB_PCBV01_FWV03(deviceId);
        break;

    case DeviceE2HCIntAdc_V01:
        messageDispatcher = new MessageDispatcher_e2HC_V01(deviceId);
        break;

    case DeviceE2HCIntAdc_V02:
        messageDispatcher = new MessageDispatcher_e2HC_V02(deviceId);
        break;

    case DeviceENPRFairyLight_V01:
        messageDispatcher = new MessageDispatcher_eNPR_FL_V01(deviceId);
        break;

    case DeviceENPRFairyLight_V02:
        messageDispatcher = new MessageDispatcher_eNPR_FL_V02(deviceId);
        break;

    case DeviceENPR2Channels_V01:
        messageDispatcher = new MessageDispatcher_eNPR_2Channels_V01(deviceId);
        break;

    case DeviceENPR2Channels_V02:
        messageDispatcher = new MessageDispatcher_eNPR_2Channels_V02(deviceId);
        break;

    case DeviceENPR2Channels_V01_vcm:
        messageDispatcher = new MessageDispatcher_eNPR_2Channels_V01_vcm(deviceId);
        break;

    case DeviceOrbitMiniSineAndTriggerIn:
        messageDispatcher = new MessageDispatcher_e4n_SineInputSync(deviceId);
        break;

    case DeviceOrbitMiniSineAndTriggerIn_FwV02:
        messageDispatcher = new MessageDispatcher_e4n_SineInputSync_FwV02(deviceId);
        break;

    case DeviceE16nSine_V01:
        messageDispatcher = new MessageDispatcher_e16n_sine_V01(deviceId);
        break;

    case DeviceE16nSine_V02:
        messageDispatcher = new MessageDispatcher_e16n_sine_V02(deviceId);
        break;

    case DeviceENPRNanopipette_V01:
        messageDispatcher = new MessageDispatcher_eNPR_2Channels_V03(deviceId);
        break;

    case DeviceE4TtlPulseTrain_V01:
        messageDispatcher = new MessageDispatcher_e4e_trigger_V01(deviceId);
        break;

    case DeviceE2Uln_V01:
        messageDispatcher = new MessageDispatcher_e2uln_V01(deviceId);
        break;

    case DeviceE16nRamps_V01:
        messageDispatcher = new MessageDispatcher_e16n_ramps_V01(deviceId);
        break;

    case DeviceFakeENPR:
        messageDispatcher = new MessageDispatcher_fake_eNPR(deviceId);
        break;

    case DeviceFakeENPRHC:
        messageDispatcher = new MessageDispatcher_fake_eNPR_HC(deviceId);
        break;

    case DeviceFakeE16n:
        messageDispatcher = new MessageDispatcher_fake_e16n(deviceId);
        break;

    case DeviceFakeE16FastPulses:
        messageDispatcher = new MessageDispatcher_fake_e16FastPulses(deviceId);
        break;

    default:
        if (ftdiEeprom != nullptr) {
            delete ftdiEeprom;
        }
        return ErrorDeviceTypeNotRecognized;
    }

    if (messageDispatcher != nullptr) {
        ret = messageDispatcher->init();
        if (ret != Success) {
            return ret;
        }

        ret = messageDispatcher->connect(ftdiEeprom);

        if (ret != Success) {
            messageDispatcher->disconnectDevice();
            delete messageDispatcher;
            messageDispatcher = nullptr;
        }
    }

    return ret;
}

ErrorCodes_t MessageDispatcher::disconnectDevice() {
    if (!connected || stopConnectionFlag) {
        return ErrorDeviceNotConnected;
    }
    stopConnectionFlag = true;

    this->joinCommunicationThreads();

    this->deinit();

    stopCommunication();

    if (ftdiEeprom != nullptr) {
        delete ftdiEeprom;
        ftdiEeprom = nullptr;
    }

    connected = false;
    return Success;
}

/****************\
 *  Tx methods  *
\****************/

ErrorCodes_t MessageDispatcher::turnOnLsbNoise(bool flag) {
    this->initializeLsbNoise(!flag);
    return Success;
}

ErrorCodes_t MessageDispatcher::convertVoltageValue(uint16_t uintValue, double &fltValue) {
    fltValue = (((double)((int16_t)uintValue))+lsbNoiseArray[lsbNoiseIdx])*voltageResolution;
    lsbNoiseIdx = (lsbNoiseIdx+1)&LSB_NOISE_ARRAY_MASK;

    return Success;
}

ErrorCodes_t MessageDispatcher::convertCurrentValue(uint16_t uintValue, uint16_t channelIdx, double &fltValue) {
    fltValue = (((double)((int16_t)uintValue))+lsbNoiseArray[lsbNoiseIdx])*currentResolutions[channelIdx];
    lsbNoiseIdx = (lsbNoiseIdx+1)&LSB_NOISE_ARRAY_MASK;

    return Success;
}

ErrorCodes_t MessageDispatcher::convertGpValue(uint16_t uintValue, uint16_t channelIdx, double &fltValue) {
    fltValue = ((double)uintValue)*gpResolutions[channelIdx]+gpOffsets[channelIdx];

    return Success;
}

ErrorCodes_t MessageDispatcher::setVoltageRange(uint16_t voltageRangeIdx, bool applyFlag) {
    if (voltageRangeIdx >= voltageRangesNum) {
        return ErrorValueOutOfRange;
    }
    selectedVoltageRangeIdx = voltageRangeIdx;
    voltageRange = voltageRangesArray[selectedVoltageRangeIdx];
    voltageResolution = voltageRangesArray[selectedVoltageRangeIdx].step*(double)voltageRangeDivider;

    this->setFerdParameters();

    voltageRangeCoder->encode(selectedVoltageRangeIdx, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setVoltageReferenceRange(uint16_t voltageRangeIdx, bool applyFlag) {
    if (voltageRangeIdx >= voltageReferenceRangesNum) {
        return ErrorValueOutOfRange;
    }
    selectedVoltageReferenceRangeIdx = voltageRangeIdx;
    voltageReferenceRange = voltageReferenceRangesArray[selectedVoltageReferenceRangeIdx];

    voltageReferenceRangeCoder->encode(selectedVoltageReferenceRangeIdx, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    this->manageVoltageReference();

    return Success;
}

ErrorCodes_t MessageDispatcher::setCurrentRange(uint16_t currentRangeIdx, uint16_t channelIdx, bool applyFlag) {
    if (currentRangeIdx < currentRangesNum) {
        selectedCurrentRangeIdx = currentRangeIdx; /*! \todo FCON funziona solo con un range */
        if (channelIdx < currentChannelsNum) {
            selectedCurrentRangesIdx[channelIdx] = currentRangeIdx;
            currentRanges[channelIdx] = currentRangesArray[selectedCurrentRangesIdx[channelIdx]];
            currentResolutions[channelIdx] = currentRangesArray[selectedCurrentRangesIdx[channelIdx]].step;

            this->setFerdParameters();

            currentRangeCoders[channelIdx]->encode(selectedCurrentRangesIdx[channelIdx], txStatus);
            if (applyFlag) {
                this->stackOutgoingMessage(txStatus);
            }

            return Success;

        } else if (channelIdx == currentChannelsNum) {

            for (channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
                selectedCurrentRangesIdx[channelIdx] = currentRangeIdx;
                currentRanges[channelIdx] = currentRangesArray[selectedCurrentRangesIdx[channelIdx]];
                currentResolutions[channelIdx] = currentRangesArray[selectedCurrentRangesIdx[channelIdx]].step;
                auto coderIdx = channelIdx<currentRangeCoders.size() ? channelIdx : 0;
                currentRangeCoders[coderIdx]->encode(selectedCurrentRangesIdx[channelIdx], txStatus);
            }

            this->setFerdParameters();

            if (applyFlag) {
                this->stackOutgoingMessage(txStatus);
            }

            return Success;

        } else {
            return ErrorValueOutOfRange;
        }

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setGpRange(uint16_t gpRangeIdx, uint16_t channelIdx, bool applyFlag) {
    if (channelIdx >= gpRangesNum.size()) {
        return ErrorValueOutOfRange;
    }

    if (gpRangeIdx > gpRangesNum[channelIdx]) {
        return ErrorValueOutOfRange;
    }

    selectedGpRangesIdx[channelIdx] = gpRangeIdx;
    gpRanges[channelIdx] = gpRangesArray[channelIdx][gpRangeIdx];
    gpResolutions[channelIdx] = gpRanges[channelIdx].step;
    gpOffsets[channelIdx] = gpRanges[channelIdx].min;

    gpRangeCoders[channelIdx]->encode(gpRangeIdx, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setSamplingRate(uint16_t samplingRateIdx, bool applyFlag) {
    if (samplingRateIdx < samplingRatesNum) {
        selectedSamplingRateIdx = samplingRateIdx;
        baseSamplingRate = realSamplingRatesArray[selectedSamplingRateIdx];
        samplingRate = baseSamplingRate*(double)oversamplingRatio;
        integrationStep = integrationStepArray[selectedSamplingRateIdx]/(double)oversamplingRatio;

        this->setRawDataFilter(rawDataFilterCutoffFrequency, rawDataFilterLowPassFlag, rawDataFilterActiveFlag);
        this->computeMinimumPacketNumber();
        this->setFerdParameters();

        samplingRateCoder->encode(selectedSamplingRateIdx, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setOversamplingRatio(uint16_t oversamplingRatioIdx, bool applyFlag) {
    if (oversamplingRatioIdx < oversamplingRatiosNum) {
        selectedOversamplingRatioIdx = oversamplingRatioIdx;
        oversamplingRatio = oversamplingRatiosArray[selectedOversamplingRatioIdx];

        samplingRate = baseSamplingRate*(double)oversamplingRatio;
        integrationStep = integrationStepArray[selectedSamplingRateIdx]/(double)oversamplingRatio;

        this->setRawDataFilter(rawDataFilterCutoffFrequency, rawDataFilterLowPassFlag, rawDataFilterActiveFlag);
        this->computeMinimumPacketNumber();
        this->setFerdParameters();

        oversamplingRatioCoder->encode(selectedOversamplingRatioIdx, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setClockDiv(uint16_t ckdiv) {
    if (clockDivCoder == nullptr) {
        return ErrorFeatureNotImplemented;
    }

    clockDivCoder->encode(ckdiv, txStatus);
    this->stackOutgoingMessage(txStatus);
    return Success;
}


ErrorCodes_t MessageDispatcher::setVoltageStimulusLpf(uint16_t filterIdx, bool applyFlag) {
    if (filterIdx < voltageStimulusLpfOptionsNum) {
        dacIntFilterCoder->encode(filterIdx, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setVoltageReferenceLpf(uint16_t filterIdx, bool applyFlag) {
    if (filterIdx < voltageReferenceLpfOptionsNum) {
        dacExtFilterCoder->encode(filterIdx, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::selectStimulusChannel(uint16_t channelIdx, bool on, bool applyFlag) {
    if ((channelIdx < currentChannelsNum) && selectStimulusChannelFlag) {
        selectStimulusChannelStates[channelIdx] = on;
        uint32_t selectStimulusChannelState = 0;
        for (unsigned int idx = 0; idx < currentChannelsNum; idx++) {
            selectStimulusChannelState |= (selectStimulusChannelStates[idx] ? (uint32_t)1 : 0) << idx;
        }
        selectStimulusChannelCoder->encode(selectStimulusChannelState, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else if ((channelIdx == currentChannelsNum) && singleChannelSSCFlag) {
        for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
            this->selectStimulusChannel(channelIdx, on, false);
        }
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        if (((channelIdx < currentChannelsNum) && !selectStimulusChannelFlag) ||
                ((channelIdx == currentChannelsNum) && !singleChannelSSCFlag)) {
            return ErrorFeatureNotImplemented;

        } else {
            return ErrorValueOutOfRange;
        }
    }
}

ErrorCodes_t MessageDispatcher::digitalOffsetCompensation(uint16_t channelIdx, bool on, bool applyFlag) {
    if ((channelIdx < currentChannelsNum) && digitalOffsetCompensationFlag) {
        digitalOffsetCompensationStates[channelIdx] = on;
        uint32_t digitalOffsetCompensationState = 0;
        for (unsigned int idx = 0; idx < currentChannelsNum; idx++) {
            digitalOffsetCompensationState |= (digitalOffsetCompensationStates[idx] ? (uint32_t)1 : 0) << idx;
        }
        digitalOffsetCompensationCoder->encode(digitalOffsetCompensationState, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else if ((channelIdx == currentChannelsNum) && singleChannelDOCFlag) {
        for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
            this->digitalOffsetCompensation(channelIdx, on, false);
        }
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        if (((channelIdx < currentChannelsNum) && !digitalOffsetCompensationFlag) ||
                ((channelIdx == currentChannelsNum) && !singleChannelDOCFlag)) {
            return ErrorFeatureNotImplemented;

        } else {
            return ErrorValueOutOfRange;
        }
    }
}

ErrorCodes_t MessageDispatcher::digitalOffsetCompensationAutostop(bool on, bool applyFlag) {
    if (selectableDOCAutostopFlag) {
        digitalOffsetCompensationAutostopCoder->encode(on, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::zap(uint16_t channelIdx, bool applyFlag) {
    if ((channelIdx < currentChannelsNum) && singleChannelZapFlag) {
        zapStates[channelIdx] = !zapStates[channelIdx];
        uint32_t zapState = 0;
        for (unsigned int idx = 0; idx < currentChannelsNum; idx++) {
            zapState |= (zapStates[idx] ? (uint32_t)1 : 0) << idx;
        }
        zapCoder->encode(zapState, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else if ((channelIdx == currentChannelsNum) && zappableDeviceFlag) {
        for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
            this->zap(channelIdx, false);
        }
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        if (((channelIdx < currentChannelsNum) && !singleChannelZapFlag) ||
                ((channelIdx == currentChannelsNum) && !zappableDeviceFlag)) {
            return ErrorFeatureNotImplemented;

        } else {
            return ErrorValueOutOfRange;
        }
    }
}

ErrorCodes_t MessageDispatcher::switchChannelOn(uint16_t channelIdx, bool on, bool applyFlag) {
    if ((channelIdx < currentChannelsNum) && singleChannelOnFlag) {
        channelOnStates[channelIdx] = on;
        uint32_t channelOnState = 0;
        for (unsigned int idx = 0; idx < currentChannelsNum; idx++) {
            channelOnState |= (channelOnStates[idx] ? (uint32_t)1 : 0) << idx;
        }
        channelOnCoder->encode(channelOnState, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else if ((channelIdx == currentChannelsNum) && channelOnFlag) {
        for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
            this->switchChannelOn(channelIdx, on, false);
        }
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        if (((channelIdx < currentChannelsNum) && !singleChannelOnFlag) ||
                ((channelIdx == currentChannelsNum) && !channelOnFlag)) {
            return ErrorFeatureNotImplemented;

        } else {
            return ErrorValueOutOfRange;
        }
    }
}

ErrorCodes_t MessageDispatcher::switchVcSel0(bool on) {
    VcSel0Coder->encode(on ? 1 : 0, txStatus);
    this->stackOutgoingMessage(txStatus);

    return Success;
}

ErrorCodes_t MessageDispatcher::switchVcSel1(bool on) {
    VcSel1Coder->encode(on ? 1 : 0, txStatus);
    this->stackOutgoingMessage(txStatus);

    return Success;
}

ErrorCodes_t MessageDispatcher::turnOnDigitalOutput(bool on) {
    if (!digOutImplementedFlag) {
        return ErrorFeatureNotImplemented;
    }

    digOutCoder->encode(on ? 1 : 0, txStatus);
    this->stackOutgoingMessage(txStatus);
    return Success;
}

ErrorCodes_t MessageDispatcher::turnLedOn(uint16_t ledIndex, bool on) {
    if (ledIndex >= ledsNum) {
        return ErrorValueOutOfRange;
    }

    ledsCoders[ledIndex]->encode(on ? 1 : 0, txStatus);
    this->stackOutgoingMessage(txStatus);
    return Success;
}

ErrorCodes_t MessageDispatcher::enableFrontEndResetDenoiser(bool on) {
    if (!ferdImplementedFlag) {
        return ErrorFeatureNotImplemented;
    }

    ferdFlag = on;
    return Success;
}

ErrorCodes_t MessageDispatcher::resetDevice() {
    if (deviceResetCoder == nullptr) {
        return ErrorFeatureNotImplemented;
    }
    deviceResetCoder->encode(1, txStatus);
    this->stackOutgoingMessage(txStatus);

    deviceResetCoder->encode(0, txStatus);
    this->stackOutgoingMessage(txStatus);
    if (deviceResetOverrideCoder != nullptr) {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        deviceResetOverrideCoder->encode(1, txStatus);
        this->stackOutgoingMessage(txStatus);
        deviceResetOverrideCoder->encode(0, txStatus);
        this->stackOutgoingMessage(txStatus);
    }

    this->resetCalib();

    return Success;
}

ErrorCodes_t MessageDispatcher::resetDeviceAndWaitTrigger() {
    if (deviceResetCoder == nullptr) {
        return ErrorFeatureNotImplemented;
    }
    deviceResetCoder->encode(1, txStatus);
    this->stackOutgoingMessage(txStatus);

    deviceResetCoder->encode(0, txStatus);
    this->stackOutgoingMessage(txStatus);

    this->resetCalib();

    return Success;
}

ErrorCodes_t MessageDispatcher::holdDeviceReset(bool flag) {
    if (deviceResetCoder == nullptr) {
        return ErrorFeatureNotImplemented;
    }
    if (!flag) {
        deviceResetCoder->encode(0, txStatus);
        if (deviceResetOverrideCoder != nullptr) {
            deviceResetOverrideCoder->encode(1, txStatus);
        }
        this->stackOutgoingMessage(txStatus);

        if (deviceResetOverrideCoder != nullptr) {
            deviceResetOverrideCoder->encode(0, txStatus);
            this->stackOutgoingMessage(txStatus);
        }
    }
    else {
        deviceResetCoder->encode(1, txStatus);
    }
    return Success;
}

ErrorCodes_t MessageDispatcher::resetDigitalOffsetCompensation() {
    if (digitalOffsetCompensationResetFlag) {
        digitalOffsetCompensationResetCoder->encode(1, txStatus);
        this->stackOutgoingMessage(txStatus);
        digitalOffsetCompensationResetCoder->encode(0, txStatus);
        this->stackOutgoingMessage(txStatus);

    } else {
        return ErrorFeatureNotImplemented;
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::resetCalib() {
    if (resetCalibrationFlag) {
        calibResetCoder->encode(1, txStatus);
        this->stackOutgoingMessage(txStatus);
        calibResetCoder->encode(0, txStatus);
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::resetDigitalOffsetCompensation(bool) {
    ErrorCodes_t ret = Success;
    //    uint16_t dataLength = switchesStatusLength;
    //    vector <uint16_t> txDataMessage(dataLength);
    //    this->switches2DataMessage(txDataMessage);

    //    unsigned int resetIdx = ResetIndexDigitalOffsetCompensation;

    //    if (reset) {
    //        txDataMessage[resetWord[resetIdx]] |= resetByte[resetIdx];

    //    } else {
    //        txDataMessage[resetWord[resetIdx]] &= ~resetByte[resetIdx];
    //    }

    //    ret = this->manageOutgoingMessageLife(MsgDirectionEdrToDevice+MsgTypeIdSwitchCtrl, txDataMessage, dataLength);
    //    if (ret == Success) {
    //        this->dataMessage2Switches(txDataMessage);
    //    }
    return ret;
}

ErrorCodes_t MessageDispatcher::sendCommands() {
    this->stackOutgoingMessage(txStatus);

    return Success;
}

ErrorCodes_t MessageDispatcher::selectVoltageProtocol(unsigned int idx, bool applyFlag) {
    if (idx >= protocolsNames.size()) {
        return ErrorValueOutOfRange;
    }
    protocolsSelectCoder->encode(idx, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::applyVoltageProtocol() {
    this->remapProtocolParameters();
    protocolStartCoder->encode(1, txStatus);
    this->stackOutgoingMessage(txStatus);
    protocolStartCoder->encode(0, txStatus);

    return Success;
}

ErrorCodes_t MessageDispatcher::setProtocolVoltage(unsigned int idx, Measurement_t voltage, bool applyFlag) {
    if (idx >= protocolVoltagesNum) {
        return ErrorValueOutOfRange;
    }
    selectedProtocolVoltage[idx] = voltage;
    voltage.convertValue(protocolVoltageRanges[idx].prefix);
    protocolVoltageCoders[idx]->encode(voltage.value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setProtocolTime(unsigned int idx, Measurement_t time, bool applyFlag) {
    if (idx >= protocolTimesNum) {
        return ErrorValueOutOfRange;
    }
    time.convertValue(protocolTimeRanges[idx].prefix);
    protocolTimeCoders[idx]->encode(time.value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setProtocolSlope(unsigned int idx, Measurement_t slope, bool applyFlag) {
    if (idx >= protocolSlopesNum) {
        return ErrorValueOutOfRange;
    }
    slope.convertValue(protocolSlopeRanges[idx].prefix);
    protocolSlopeCoders[idx]->encode(slope.value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setProtocolFrequency(unsigned int idx, Measurement_t frequency, bool applyFlag) {
    if (idx >= protocolFrequenciesNum) {
        return ErrorValueOutOfRange;
    }
    frequency.convertValue(protocolFrequencyRanges[idx].prefix);
    protocolFrequencyCoders[idx]->encode(frequency.value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setProtocolAdimensional(unsigned int idx, Measurement_t adimensional, bool applyFlag) {
    if (idx >= protocolAdimensionalsNum) {
        return ErrorValueOutOfRange;
    }
    adimensional.convertValue(protocolAdimensionalRanges[idx].prefix);
    protocolAdimensionalCoders[idx]->encode(adimensional.value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::checkSelectedProtocol(unsigned int idx, string &message) {
    selectedProtocol = idx;
    if (this->checkProtocolValidity(message)) {
        return Success;

    }
    return ErrorInvalidProtocolParameters;
}

ErrorCodes_t MessageDispatcher::checkProtocolVoltage(unsigned int idx, Measurement_t voltage, string &message) {
    selectedProtocolVoltage[idx] = voltage;
    if (this->checkProtocolValidity(message)) {
        return Success;

    } else {
        return ErrorInvalidProtocolParameters;
    }
}

ErrorCodes_t MessageDispatcher::checkProtocolTime(unsigned int idx, Measurement_t time, string &message) {
    selectedProtocolTime[idx] = time;
    if (this->checkProtocolValidity(message)) {
        return Success;

    } else {
        return ErrorInvalidProtocolParameters;
    }
}

ErrorCodes_t MessageDispatcher::checkProtocolSlope(unsigned int idx, Measurement_t slope, string &message) {
    selectedProtocolSlope[idx] = slope;
    if (this->checkProtocolValidity(message)) {
        return Success;

    } else {
        return ErrorInvalidProtocolParameters;
    }
}

ErrorCodes_t MessageDispatcher::checkProtocolFrequency(unsigned int idx, Measurement_t frequency, string &message) {
    selectedProtocolFrequency[idx] = frequency;
    if (this->checkProtocolValidity(message)) {
        return Success;

    } else {
        return ErrorInvalidProtocolParameters;
    }
}

ErrorCodes_t MessageDispatcher::checkProtocolAdimensional(unsigned int idx, Measurement_t adimensional, string &message) {
    selectedProtocolAdimensional[idx] = adimensional;
    if (this->checkProtocolValidity(message)) {
        return Success;

    } else {
        return ErrorInvalidProtocolParameters;
    }
}

ErrorCodes_t MessageDispatcher::setVoltageOffset(unsigned int idx, Measurement_t voltage, bool applyFlag) {
    if (voltageOffsetCoders.empty()) {
        Measurement_t duration = {0.0, UnitPfxNone, "s"};
        return this->setVoltageRampOffset(idx, voltage, voltage, duration, applyFlag);
    }
    if (idx == currentChannelsNum) {
        for (idx = 0; idx < currentChannelsNum; idx++) {
            voltage.convertValue(selectedVoltageOffset[idx].prefix);
            voltageOffsetCoders[idx]->encode(voltage.value, txStatus);
        }

        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }
        return Success;
    }
    if (idx < currentChannelsNum) {
        voltage.convertValue(selectedVoltageOffset[idx].prefix);
        voltageOffsetCoders[idx]->encode(voltage.value, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }
        return Success;
    }
    return ErrorValueOutOfRange;
}

ErrorCodes_t MessageDispatcher::checkVoltageOffset(unsigned int idx, Measurement_t voltage, string &message) {
    voltage.convertValue(selectedVoltageOffset[idx].prefix);
    selectedVoltageOffset[idx] = voltage;
    minSelectedVoltageOffset = voltage;
    maxSelectedVoltageOffset = voltage;

    for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
        if (selectedVoltageOffset[channelIdx].value < minSelectedVoltageOffset.value) {
            minSelectedVoltageOffset.value = selectedVoltageOffset[channelIdx].value;

        } else if (selectedVoltageOffset[channelIdx].value > maxSelectedVoltageOffset.value) {
            maxSelectedVoltageOffset.value = selectedVoltageOffset[channelIdx].value;
        }
    }

    if (this->checkProtocolValidity(message)) {
        return Success;

    } else {
        return ErrorInvalidProtocolParameters;
    }
}

ErrorCodes_t MessageDispatcher::setVoltageRampOffset(unsigned int idx, Measurement_t initialVoltage, Measurement_t finalVoltage, Measurement_t duration, bool applyFlag) {
    if (vInitRampOffsetCoders.empty()) {
        return ErrorFeatureNotImplemented;
    }
    if (idx > currentChannelsNum) {
        return ErrorValueOutOfRange;
    }
    if (idx == currentChannelsNum) {
        for (idx = 0; idx < currentChannelsNum; idx++) {
            this->setVoltageRampOffset(idx, initialVoltage, finalVoltage, duration, false);
        }

        this->stackOutgoingMessage(txStatus);
        return Success;
    }

    double q;
    double r;
    initialVoltage.convertValue(voltageRangesArray[selectedVoltageRangeIdx].prefix);
    initialVoltage.value = vInitRampOffsetCoders[selectedVoltageRangeIdx][idx]->encode(initialVoltage.value, txStatus);
    finalVoltage.convertValue(voltageRangesArray[selectedVoltageRangeIdx].prefix);
    finalVoltage.value = vFinalRampOffsetCoders[selectedVoltageRangeIdx][idx]->encode(finalVoltage.value, txStatus);
    /*! \todo FCON qui bisognerebbe salvare i parametri (almeno la tensione finale) in modo che durante un cambio della VcVoltageRange si possa aggiornare il parametro come avviene per gli hold Offset */
    duration.convertValue(UnitPfxMilli);
    duration.value = tRampOffsetCoders[idx]->encode(duration.value, txStatus);
    if (duration.value == 0.0) {
        q = 0.0;
        initialVoltage.value = vInitRampOffsetCoders[selectedVoltageRangeIdx][idx]->encode(finalVoltage.value, txStatus);
    }
    else {
        q = (finalVoltage.value-initialVoltage.value)/duration.value;
        q = quotRampOffsetCoders[selectedVoltageRangeIdx][idx]->encode(q, txStatus);
    }

    r = (finalVoltage.value-initialVoltage.value)-duration.value*q;
    remRampOffsetCoders[selectedVoltageRangeIdx][idx]->encode(r, txStatus);
    activateRampOffsetCoders[idx]->encode(1, txStatus);

    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    activateRampOffsetCoders[idx]->encode(0, txStatus);
    return Success;
}

ErrorCodes_t MessageDispatcher::applyInsertionPulse(Measurement_t voltage, Measurement_t duration) {
    if (insertionPulseImplemented) {
        this->selectVoltageProtocol(0, false);
        this->applyVoltageProtocol();

        voltage.convertValue(insertionPulseVoltageRange.prefix);
        duration.convertValue(insertionPulseDurationRange.prefix);

        insertionPulseVoltageCoder->encode(voltage.value, txStatus);
        insertionPulseDurationCoder->encode(duration.value, txStatus);
        insertionPulseApplyCoder->encode(1, txStatus);
        this->stackOutgoingMessage(txStatus);
        insertionPulseApplyCoder->encode(0, txStatus);

        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::applyReferencePulse(Measurement_t voltage, Measurement_t duration) {
    if (referencePulseImplemented) {
        this->selectVoltageProtocol(0, false);
        this->applyVoltageProtocol();

        voltage.convertValue(referencePulseVoltageRange.prefix);
        duration.convertValue(referencePulseDurationRange.prefix);

        referencePulseVoltageCoder->encode(voltage.value, txStatus);
        referencePulseDurationCoder->encode(duration.value, txStatus);
        referencePulseApplyCoder->encode(1, txStatus);
        this->stackOutgoingMessage(txStatus);
        referencePulseApplyCoder->encode(0, txStatus);

        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::applyReferencePulseTrain(Measurement_t voltage, Measurement_t duration, Measurement_t period, uint16_t number) {
    if (referencePulseTrainImplemented) {
        this->selectVoltageProtocol(0, false);
        this->applyVoltageProtocol();

        voltage.convertValue(referencePulseVoltageRange.prefix);
        duration.convertValue(referencePulseDurationRange.prefix);
        period.convertValue(referencePulseDurationRange.prefix);
        if (period <= duration) {
            return ErrorValueOutOfRange;
        }

        if (number < 1) {
            return ErrorValueOutOfRange;
        }

        referencePulseVoltageCoder->encode(voltage.value, txStatus);
        referencePulseDurationCoder->encode(duration.value, txStatus);
        referencePulseWaitTimeCoder->encode(period.value-duration.value, txStatus);
        referencePulseNumberCoder->encode(number, txStatus);
        referencePulseApplyCoder->encode(1, txStatus);
        this->stackOutgoingMessage(txStatus);
        referencePulseApplyCoder->encode(0, txStatus);

        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::overrideReferencePulse(bool flag, bool applyFlag) {
    if (overrideReferencePulseImplemented) {
        if (flag) {
            overrideReferencePulseApplyCoder->encode(1, txStatus);

        } else {
            overrideReferencePulseApplyCoder->encode(0, txStatus);
        }

        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::setRawDataFilter(Measurement_t cutoffFrequency, bool lowPassFlag, bool activeFlag) {
    if (activeFlag && ((cutoffFrequency.value <= 0.0) || (cutoffFrequency >= samplingRate*0.5))) {
        return ErrorValueOutOfRange;
    }
    rawDataFilterCutoffFrequency = cutoffFrequency;
    rawDataFilterLowPassFlag = lowPassFlag;
    rawDataFilterActiveFlag = activeFlag;
    this->computeFilterCoefficients();

    return Success;
}

ErrorCodes_t MessageDispatcher::applyDacExt(Measurement_t voltage, bool applyFlag) {
    if (!dacExtControllableFlag) {
        return ErrorFeatureNotImplemented;
    }
    if (dacExtCoders.empty()) {
        Measurement_t duration = {0.0, UnitPfxNone, "s"};
        return this->setVoltageReferenceRampOffset(voltage, voltage, duration, applyFlag);
    }
    voltage.convertValue(voltageReferenceRange.prefix);
    voltageReference = voltage;
    if (invertedDacExtFlag) {
        dacExtCoders[selectedVoltageReferenceRangeIdx]->encode(-voltage.value, txStatus);
    }
    else {
        dacExtCoders[selectedVoltageReferenceRangeIdx]->encode(voltage.value, txStatus);
        voltageReference.value = -voltageReference.value;
    }

    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    this->manageVoltageReference();

    return Success;
}

ErrorCodes_t MessageDispatcher::setVoltageReferenceRampOffset(Measurement_t initialVoltage, Measurement_t finalVoltage, Measurement_t duration, bool applyFlag) {
    if (vRefInitRampOffsetCoders.empty()) {
        return ErrorFeatureNotImplemented;
    }

    double q;
    double r;
    initialVoltage.convertValue(voltageReferenceRangesArray[selectedVoltageReferenceRangeIdx].prefix);
    initialVoltage.value = vRefInitRampOffsetCoders[selectedVoltageReferenceRangeIdx]->encode(initialVoltage.value, txStatus);
    finalVoltage.convertValue(voltageReferenceRangesArray[selectedVoltageReferenceRangeIdx].prefix);
    finalVoltage.value = vRefFinalRampOffsetCoders[selectedVoltageReferenceRangeIdx]->encode(finalVoltage.value, txStatus);
    /*! \todo FCON qui bisognerebbe salvare i parametri (almeno la tensione finale) in modo che durante un cambio della VcVoltageRange si possa aggiornare il parametro come avviene per gli hold Offset */
    duration.convertValue(refRampTimeRange.prefix);
    duration.value = tRefRampOffsetCoder->encode(duration.value, txStatus);
    if (duration.value == 0.0) {
        q = 0.0;
        initialVoltage.value = vRefInitRampOffsetCoders[selectedVoltageReferenceRangeIdx]->encode(finalVoltage.value, txStatus);
    }
    else {
        q = (finalVoltage.value-initialVoltage.value)/duration.value;
        q = quotRefRampOffsetCoders[selectedVoltageReferenceRangeIdx]->encode(q, txStatus);
    }

    r = (finalVoltage.value-initialVoltage.value)-duration.value*q;
    remRefRampOffsetCoders[selectedVoltageReferenceRangeIdx]->encode(r, txStatus);
    activateRefRampOffsetCoder->encode(1, txStatus);

    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    activateRefRampOffsetCoder->encode(0, txStatus);
    return Success;
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave1Voltage(unsigned int idx, Measurement_t voltage, bool applyFlag) {
    if (idx < fastPulseW1num) {
        voltage.convertValue(fastPulseW1VoltageRange.prefix);
        fastPulseW1Voltages[idx] = voltage;
        fastPulseW1VoltageCoder[idx]->encode(voltage.value, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave1Time(unsigned int idx, Measurement_t time, bool applyFlag) {
    if (idx < fastPulseW1num) {
        time.convertValue(fastPulseW1TimeRange.prefix);
        fastPulseW1Times[idx] = time;
        fastPulseW1TimeCoder[idx]->encode(time.value, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave2Voltage(unsigned int idx, Measurement_t voltage, bool applyFlag) {
    if (idx < fastPulseW2num) {
        voltage.convertValue(fastPulseW2VoltageRange.prefix);
        fastPulseW2Voltages[idx] = voltage;
        fastPulseW2VoltageCoder[idx]->encode(voltage.value, txStatus);
        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave2Time(unsigned int idx, Measurement_t time, bool applyFlag) {
    if (idx < fastPulseW2num) {
        time.convertValue(fastPulseW2TimeRange.prefix);
        fastPulseW2Times[idx] = time;
        fastPulseW2TimeCoder[idx]->encode(time.value, txStatus);

        if (time.value > 0.0) {
            /*! The time parameter disables the pulse/train when set to 0. So restore duration, period and pulses/train when the time is set greater than 0 ... */
            fastPulseW2DurationCoder[idx]->encode(fastPulseW2Durations[idx].value, txStatus);
            if (fastPulseTrainProtocolImplementatedFlag) {
                fastPulseW2WaitTimeCoder[idx]->encode(fastPulseW2Periods[idx].value-fastPulseW2Durations[idx].value, txStatus);
                fastPulseW2NumberCoder[idx]->encode(fastPulseW2PulsesNumbers[idx], txStatus);
            }

        } else {
            /*! ... otherwise set duration and period to 0 and pulse number to 1 (this must never be 0) */
            fastPulseW2DurationCoder[idx]->encode(0.0, txStatus);
            if (fastPulseTrainProtocolImplementatedFlag) {
                fastPulseW2WaitTimeCoder[idx]->encode(0.0, txStatus);
                fastPulseW2NumberCoder[idx]->encode(1, txStatus);
            }
        }

        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave2Duration(unsigned int idx, Measurement_t time, bool applyFlag) {
    if (idx < fastPulseW2num) {
        time.convertValue(fastPulseW2DurationRange.prefix);
        fastPulseW2Durations[idx] = time;
        if (fastPulseTrainProtocolImplementatedFlag) {
            if (time >= fastPulseW2Periods[idx]) {
                return ErrorValueOutOfRange;
            }

            if (fastPulseW2Times[idx].value > 0.0) {
                /*! Inhibit this control when the time is 0 (pulse/train disabled) */
                fastPulseW2WaitTimeCoder[idx]->encode(fastPulseW2Periods[idx].value-fastPulseW2Durations[idx].value, txStatus);
            }
        }

        if (fastPulseW2Times[idx].value > 0.0) {
            /*! Inhibit this control when the time is 0 (pulse/train disabled) */
            fastPulseW2DurationCoder[idx]->encode(time.value, txStatus);

        } else {
            fastPulseW2DurationCoder[idx]->encode(0.0, txStatus);
        }

        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave2Period(unsigned int idx, Measurement_t time, bool applyFlag) {
    if (idx < fastPulseW2num) {
        time.convertValue(fastPulseW2PeriodRange.prefix);
        fastPulseW2Periods[idx] = time;
        if (time <= fastPulseW2Durations[idx]) {
            return ErrorValueOutOfRange;
        }

        if (fastPulseW2Times[idx].value > 0.0) {
            /*! Inhibit this control when the time is 0 (pulse/train disabled) */
            fastPulseW2WaitTimeCoder[idx]->encode(fastPulseW2Periods[idx].value-fastPulseW2Durations[idx].value, txStatus);
            fastPulseW2DurationCoder[idx]->encode(fastPulseW2Durations[idx].value, txStatus);

        } else {
            fastPulseW2DurationCoder[idx]->encode(0.0, txStatus);
        }

        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setFastReferencePulseProtocolWave2PulseNumber(unsigned int idx, uint16_t pulsesNumber, bool applyFlag) {
    if ((idx < fastPulseW2num) && (pulsesNumber > 0)) {
        fastPulseW2PulsesNumbers[idx] = pulsesNumber;
        if (fastPulseW2Times[idx].value > 0.0) {
            /*! Inhibit this control when the time is 0 (pulse/train disabled) */
            fastPulseW2NumberCoder[idx]->encode(pulsesNumber, txStatus);
        }

        if (applyFlag) {
            this->stackOutgoingMessage(txStatus);
        }

        return Success;

    } else {
        return ErrorValueOutOfRange;
    }
}

ErrorCodes_t MessageDispatcher::setVcmOnChannel(unsigned int chIdx, bool flag, bool applyFlag) {
    if (!vcmAbleFlag) {
        return ErrorFeatureNotImplemented;
    }
    if (chIdx >= currentChannelsNum) {
        return ErrorValueOutOfRange;
    }
    vcmForceCoders[chIdx]->encode(flag ? 1 : 0, txStatus);
    vcIntCoders[chIdx]->encode(flag ? 0 : 1, txStatus);

    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setCustomTrigger(uint16_t idx) {
    if (idx >= customTriggersNum) {
        return ErrorValueOutOfRange;
    }
    customTriggersCoders[idx]->encode(1, txStatus);
    this->stackOutgoingMessage(txStatus);
    customTriggersCoders[idx]->encode(0, txStatus);
    return Success;
}

ErrorCodes_t MessageDispatcher::setCustomFlag(uint16_t idx, bool flag, bool applyFlag) {
    if (idx >= customFlagsNum) {
        return ErrorValueOutOfRange;
    }
    customFlagsCoders[idx]->encode(flag ? 1 : 0, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }
    return Success;
}

ErrorCodes_t MessageDispatcher::setCustomOption(uint16_t idx, uint16_t value, bool applyFlag) {
    if (idx >= customOptionsNum) {
        return ErrorValueOutOfRange;
    }
    if (value >= customOptionsDescriptions[idx].size()) {
        return ErrorValueOutOfRange;
    }
    customOptionsCoders[idx]->encode(value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }
    return Success;
}

ErrorCodes_t MessageDispatcher::setCustomDouble(uint16_t idx, double value, bool applyFlag) {
    if (idx >= customDoublesNum) {
        return ErrorValueOutOfRange;
    }
    customDoublesCoders[idx]->encode(value, txStatus);
    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }
    return Success;
}

ErrorCodes_t MessageDispatcher::resetWasherError() {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::setWasherPresetSpeeds(vector <int8_t>) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::startWasher(uint16_t) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::updateWasherState() {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::updateWasherPresetSpeeds() {
    return ErrorFeatureNotImplemented;
}


ErrorCodes_t MessageDispatcher::setCompensationsChannel(uint16_t channelIdx) {
    compensationsSettingChannel = channelIdx;
    return Success;
}

ErrorCodes_t MessageDispatcher::turnCFastCompensationOn(bool on) {
    ErrorCodes_t ret;
    if (cFastCompensationControl.implemented) {
        if (compensationsSettingChannel < currentChannelsNum) {
            compensationsEnabledArray[CompensationCFast][compensationsSettingChannel] = on;
            cFastOnCoders[compensationsSettingChannel]->encode(on ? 1 : 0, txStatus);

            this->stackOutgoingMessage(txStatus);

            ret = Success;

        } else if (compensationsSettingChannel == currentChannelsNum) {
            vector <bool> flags = compensationsEnabledArray[CompensationCFast];
            for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
                compensationsEnabledArray[CompensationCFast][channelIdx] = on;
                cFastOnCoders[channelIdx]->encode(on ? 1 : 0, txStatus);
            }

            this->stackOutgoingMessage(txStatus);

            ret = Success;

        } else {
            ret = ErrorValueOutOfRange;
        }

    } else {
        ret = ErrorFeatureNotImplemented;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::setCFastCompensationOptions(uint16_t optionIdx) {
    ErrorCodes_t ret;
    if (cFastCompensationControl.implemented) {
        if (optionIdx < cFastCompensationOptions.size()) {
            //        uint16_t originalIdx = cFastCompensationOptionIdx[compensationsSettingChannel];
            //        cFastCompensationOptionIdx[compensationsSettingChannel] = optionIdx;
            //        ErrorCodes_t ret = this->setCompensationsOptions();
            //        if (ret != Success) {
            //            cFastCompensationOptionIdx[compensationsSettingChannel] = originalIdx;
            //        }
            //        return ret;

            //    } else if (optionIdx == 0) {
            ret = ErrorCommandNotImplemented;

        } else {
            ret = ErrorValueOutOfRange;
        }

    } else {
        ret = ErrorCommandNotImplemented;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::setCFastCapacitance(Measurement_t capacitance) {
    ErrorCodes_t ret;
    if (cFastCompensationControl.implemented) {
        capacitance.convertValue(cFastCompensationControl.prefix);

        if (compensationsSettingChannel < currentChannelsNum) {
            cFastCapacitance[compensationsSettingChannel] = capacitance.value;
            cFastControlCoders[compensationsSettingChannel]->encode(capacitance.value, txStatus);

            this->stackOutgoingMessage(txStatus);

            ret = Success;

        } else if (compensationsSettingChannel == currentChannelsNum) {
            for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
                cFastCapacitance[channelIdx] = capacitance.value;
                cFastControlCoders[channelIdx]->encode(capacitance.value, txStatus);
            }

            this->stackOutgoingMessage(txStatus);

            ret = Success;

        } else {
            ret = ErrorValueOutOfRange;
        }

    } else {
        ret = ErrorFeatureNotImplemented;
    }

    return ret;
}

ErrorCodes_t MessageDispatcher::enableTtlPulseTrain(bool flag) {
    if (!ttlPulseTrainImplementedFlag) {
        return ErrorFeatureNotImplemented;
    }

    if (flag) {
        ttlPulseTrainPulsesNumberCoder->encode(numberOfTtlPulses, txStatus);

    } else {
        ttlPulseTrainPulsesNumberCoder->encode(0, txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setTtlPulseTrain(Measurement_t pulseDuration, Measurement_t pulseDelay, Measurement_t period, unsigned int numberOfPulses) {
    if (!ttlPulseTrainImplementedFlag) {
        return ErrorFeatureNotImplemented;
    }

    ttlPulseTrainDelayCoder->encode(pulseDelay.getNoPrefixValue(), txStatus);
    ttlPulseTrainDurationCoder->encode(pulseDuration.getNoPrefixValue(), txStatus);
    ttlPulseTrainPeriodCoder->encode(period.getNoPrefixValue(), txStatus);
    ttlPulseTrainPulsesNumberCoder->encode(numberOfPulses, txStatus);
    numberOfTtlPulses = numberOfPulses;

    return Success;
}

ErrorCodes_t MessageDispatcher::startTtlPulseTrain() {
    if (!ttlPulseTrainImplementedFlag) {
        return ErrorFeatureNotImplemented;
    }

    ttlPulseTrainStartCoder->encode(1, txStatus);
    this->stackOutgoingMessage(txStatus);
    ttlPulseTrainStartCoder->encode(0, txStatus);

    return Success;
}

ErrorCodes_t MessageDispatcher::setExclusiveOdac(bool flag, bool applyFlag) {
    if (exclusiveOdacCoder == nullptr) {
        return ErrorFeatureNotImplemented;
    }
    exclusiveOdacCoder->encode(flag ? 1 : 0, txStatus);

    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setExclusiveChannel(uint32_t chIdx, bool exclusiveFlag, bool applyFlag) {
    if (exclusiveChannelOnCoder == nullptr) {
        return ErrorFeatureNotImplemented;
    }
    exclusiveChannelOnCoder->encode(exclusiveFlag ? 1 : 0, txStatus);
    exclusiveChannelCoder->encode(chIdx, txStatus);

    if (applyFlag) {
        this->stackOutgoingMessage(txStatus);
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::setDebugBit(uint16_t byteOffset, uint16_t bitOffset, bool status) {
    BoolCoder::CoderConfig_t boolConfig;
    boolConfig.initialByte = byteOffset;
    boolConfig.initialBit = bitOffset;
    boolConfig.bitsNum = 1;
    bitDebugCoder = new BoolArrayCoder(boolConfig);
    bitDebugCoder->encode(status ? 1 : 0, txStatus);
    this->stackOutgoingMessage(txStatus);
    delete bitDebugCoder;
    return Success;
}

ErrorCodes_t MessageDispatcher::setDebugByte(uint16_t byteOffset, uint16_t byteValue) {
    BoolCoder::CoderConfig_t boolConfig;
    boolConfig.initialByte = byteOffset;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 7;
    byteDebugCoder = new BoolArrayCoder(boolConfig);
    byteDebugCoder->encode(byteValue, txStatus);
    this->stackOutgoingMessage(txStatus);
    delete byteDebugCoder;
    return Success;
}

void MessageDispatcher::setMaxOutputPacketsNum(unsigned int maxPackets) {
    maxOutputPacketsNum = maxPackets;
}

/****************\
 *  Rx methods  *
\****************/

ErrorCodes_t MessageDispatcher::isDeviceUpgradable(string &upgradeNotes, string &notificationTag) {
    ErrorCodes_t ret = Success;

    upgradeNotes = this->upgradeNotes;
    notificationTag = this->notificationTag;
    if (upgradeNotes == "NONE") {
        ret = ErrorUpgradesNotAvailable;
    }

    return ret;
}

ErrorCodes_t MessageDispatcher::getDeviceInfo(uint8_t &deviceVersion, uint8_t &deviceSubversion, uint32_t &firmwareVersion) {
    ErrorCodes_t ret = Success;

    DeviceTuple_t tuple = ftdiEeprom->getDeviceTuple();
    deviceVersion = tuple.version;
    deviceSubversion = tuple.subversion;
    firmwareVersion = tuple.fwVersion;

    return ret;
}

ErrorCodes_t MessageDispatcher::getQueueStatus(QueueStatus_t &status) {
    unique_lock <mutex> readDataMtxLock (readDataMtx);
    if (outputBufferAvailablePackets > maxOutputPacketsNum) {
        status.availableDataPackets = maxOutputPacketsNum;

    } else {
        status.availableDataPackets = outputBufferAvailablePackets;
    }
    status.bufferOverflowFlag = outputBufferOverflowFlag;
    status.lostDataFlag = bufferDataLossFlag;
    status.saturationFlag = bufferSaturationFlag;
    if (selectedCurrentRangeIdx < currentRangesNum+1) {
        status.currentRangeIncreaseFlag = bufferIncreaseCurrentRangeFlag;

    } else {
        status.currentRangeIncreaseFlag = false;
    }

    if (selectedCurrentRangeIdx > 0) {
        status.currentRangeDecreaseFlag = bufferDecreaseCurrentRangeFlag;

    } else {
        status.currentRangeDecreaseFlag = false;
    }
    // todo this is not used for now
    status.communicationErrorFlag = false;

    outputBufferOverflowFlag = false;
    bufferDataLossFlag = false;
    bufferSaturationFlag = false;
    bufferIncreaseCurrentRangeFlag = false;
    bufferDecreaseCurrentRangeFlag = false;

    if (status.availableDataPackets == 0) {
        return WarningNoDataAvailable;

    } else {
        return Success;
    }
}

ErrorCodes_t MessageDispatcher::getDataPackets(uint16_t * &data, unsigned int packetsNumber, unsigned int &packetsRead) {
    unique_lock <mutex> readDataMtxLock(readDataMtx);
    ErrorCodes_t ret = Success;

    if (packetsNumber > outputBufferAvailablePackets) {
        ret = WarningNotEnoughDataAvailable;
        packetsNumber = outputBufferAvailablePackets;
    }

    if (packetsNumber > maxOutputPacketsNum) {
        ret = WarningNotEnoughDataAvailable;
        packetsNumber = maxOutputPacketsNum;
    }

#ifndef ER4COMMLIB_LABVIEW_WRAPPER
    data = outputDataArray;
#endif

    unsigned int channelIdx;
#ifdef OUTPUT_DATA_ONLY_FOR_ACTIVE_CHANNELS
    unsigned int dataIdx = 0;
#endif
    for (unsigned int packetIdx = 0; packetIdx < packetsNumber; packetIdx++) {
#ifdef OUTPUT_DATA_ONLY_FOR_ACTIVE_CHANNELS
        for (channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
            if (channelIdx < voltageChannelsNum) {
                data[dataIdx++] = outputDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];

            } else if (channelOnStates[channelIdx-voltageChannelsNum]) {
                data[dataIdx++] = outputDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
            }
        }
#else
        for (channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
            data[packetIdx*totalChannelsNum+channelIdx] = outputDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
        }
#endif
    }
    outputBufferReadOffset = (outputBufferReadOffset+packetsNumber)&ER4CL_OUTPUT_BUFFER_MASK;
    outputBufferAvailablePackets -= packetsNumber;
    packetsRead = packetsNumber;

    return ret;
}

ErrorCodes_t MessageDispatcher::getAllDataPackets(uint16_t * &data, uint16_t * &unfilteredData, unsigned int packetsNumber, unsigned int &packetsRead) {
    unique_lock <mutex> readDataMtxLock(readDataMtx);
    ErrorCodes_t ret = Success;

    if (packetsNumber > outputBufferAvailablePackets) {
        ret = WarningNotEnoughDataAvailable;
        packetsNumber = outputBufferAvailablePackets;
    }

    if (packetsNumber > maxOutputPacketsNum) {
        ret = WarningNotEnoughDataAvailable;
        packetsNumber = maxOutputPacketsNum;
    }

#ifndef ER4COMMLIB_LABVIEW_WRAPPER
    data = outputDataArray;
    unfilteredData = outputUnfilteredDataArray;
#endif

    unsigned int channelIdx;
#ifdef OUTPUT_DATA_ONLY_FOR_ACTIVE_CHANNELS
    unsigned int dataIdx = 0;
#endif
    for (unsigned int packetIdx = 0; packetIdx < packetsNumber; packetIdx++) {
#ifdef OUTPUT_DATA_ONLY_FOR_ACTIVE_CHANNELS
        for (channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
            if (channelIdx < voltageChannelsNum) {
                data[dataIdx] = outputDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
                unfilteredData[dataIdx++] = outputUnfiteredDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];

            } else if (channelOnStates[channelIdx-voltageChannelsNum]) {
                data[dataIdx] = outputDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
                unfilteredData[dataIdx++] = outputUnfiteredDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
            }
        }
#else
        for (channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
            data[packetIdx*totalChannelsNum+channelIdx] = outputDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
            unfilteredData[packetIdx*totalChannelsNum+channelIdx] = outputUnfiteredDataBuffer[(outputBufferReadOffset+packetIdx)&ER4CL_OUTPUT_BUFFER_MASK][channelIdx];
        }
#endif
    }
    outputBufferReadOffset = (outputBufferReadOffset+packetsNumber)&ER4CL_OUTPUT_BUFFER_MASK;
    outputBufferAvailablePackets -= packetsNumber;
    packetsRead = packetsNumber;

    return ret;
}

ErrorCodes_t MessageDispatcher::purgeData(bool purgeAlsoChannel) {
    unique_lock <mutex> readDataMtxLock(readDataMtx);
    /*! Performs a fake read of all available data samples. */
    outputBufferReadOffset = outputBufferWriteOffset;
    outputBufferAvailablePackets = 0;
    outputBufferOverflowFlag = false;
    bufferDataLossFlag = false;
    bufferSaturationFlag = false;

    if (purgeAlsoChannel) {
        Ftd2xxWrapper::FTW_Purge(* ftdiRxHandle, FT_PURGE_RX);
    }
    return Success;
}

ErrorCodes_t MessageDispatcher::getChannelsNumber(uint32_t &voltageChannelsNumber, uint32_t &currentChannelsNumber, uint32_t &gpChannelsNumber) {
    voltageChannelsNumber = voltageChannelsNum;
    currentChannelsNumber = currentChannelsNum;
    gpChannelsNumber = gpChannelsNum;
    return Success;
}

ErrorCodes_t MessageDispatcher::getCurrentRanges(vector <RangedMeasurement_t> &currentRanges, vector <uint16_t> &defaultOptions) {
    currentRanges = currentRangesArray;
    defaultOptions = defaultCurrentRangesIdx;
    return Success;
}

ErrorCodes_t MessageDispatcher::getCurrentRange(RangedMeasurement_t &currentRange, uint16_t channelIdx) {
    if (channelIdx >= selectedCurrentRangesIdx.size()) {
        return ErrorValueOutOfRange;
    }
    currentRange = currentRangesArray[selectedCurrentRangesIdx[channelIdx]];
    return Success;
}

ErrorCodes_t MessageDispatcher::hasIndependentCurrentRanges() {
    ErrorCodes_t ret = Success;
    if (!independentCurrentRangesFlag) {
        ret = ErrorFeatureNotImplemented;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::getGpRanges(std::vector <std::vector <RangedMeasurement_t>> &gpRanges, std::vector <uint16_t> &defaultOptions, std::vector <std::string> &names) {
    gpRanges = gpRangesArray;
    defaultOptions = defaultGpRangesIdx;
    names = gpNames;
    return Success;
}

ErrorCodes_t MessageDispatcher::getGpRange(RangedMeasurement_t &gpRange, uint16_t channelIdx) {
    if (channelIdx >= selectedGpRangesIdx.size()) {
        return ErrorValueOutOfRange;
    }
    gpRange = gpRangesArray[channelIdx][selectedGpRangesIdx[channelIdx]];
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageRanges(vector <RangedMeasurement_t> &voltageRanges, uint16_t &defaultOption, vector <string> &extensions) {
    voltageRanges = voltageRangesArray;
    for (uint16_t idx = 0; idx < voltageRanges.size(); idx++) {
        voltageRanges[idx].step *= (double)voltageRangeDivider;
    }
    defaultOption = defaultVoltageRangeIdx;
    extensions = voltageRangesExtensions;
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageRange(RangedMeasurement_t &voltageRange) {
    voltageRange = voltageRangesArray[selectedVoltageRangeIdx];
    voltageRange.step *= (double)voltageRangeDivider;
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageReferenceRanges(vector <RangedMeasurement_t> &ranges, uint16_t &defaultOption) {
    if (!dacExtControllableFlag) {
        return ErrorFeatureNotImplemented;
    }

    ranges = voltageReferenceRangesArray;
    defaultOption = defaultVoltageReferenceRangeIdx;
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageReferenceRange(RangedMeasurement_t &range) {
    if (!dacExtControllableFlag) {
        return ErrorFeatureNotImplemented;
    }

    range = voltageReferenceRangesArray[selectedVoltageReferenceRangeIdx];
    return Success;
}

ErrorCodes_t MessageDispatcher::getSamplingRates(vector <Measurement_t> &samplingRates, uint16_t &defaultOption) {
    samplingRates = samplingRatesArray;
    defaultOption = defaultSamplingRateIdx;
    return Success;
}

ErrorCodes_t MessageDispatcher::getSamplingRate(Measurement_t &samplingRate) {
    samplingRate = samplingRatesArray[selectedSamplingRateIdx];
    return Success;
}

ErrorCodes_t MessageDispatcher::getRealSamplingRates(vector <Measurement_t> &samplingRates) {
    samplingRates = realSamplingRatesArray;
    return Success;
}

ErrorCodes_t MessageDispatcher::getRealSamplingRate(Measurement_t &samplingRate) {
    samplingRate = realSamplingRatesArray[selectedSamplingRateIdx];
    return Success;
}

ErrorCodes_t MessageDispatcher::getOversamplingRatios(vector <uint16_t> &oversamplingRatios) {
    if (oversamplingImplemented) {
        oversamplingRatios = oversamplingRatiosArray;
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getOversamplingRatio(uint16_t &oversamplingRatio) {
    if (oversamplingImplemented) {
        oversamplingRatio = oversamplingRatiosArray[selectedOversamplingRatioIdx];
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getVoltageStimulusLpfs(vector <Measurement_t> &filterOptions, uint16_t &defaultOption, int16_t &voltageRangeIdx) {
    if (dacIntFilterAvailable) {
        filterOptions = voltageStimulusLpfOptions;
        defaultOption = voltageStimulusLpfDefaultOption;
        voltageRangeIdx = voltageStimulusLpfRange;
        return Success;

    } else {
        voltageRangeIdx = -1;
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getVoltageReferenceLpfs(vector <Measurement_t> &filterOptions, uint16_t &defaultOption, int16_t &voltageRangeIdx) {
    if (dacExtFilterAvailable) {
        filterOptions = voltageReferenceLpfOptions;
        defaultOption = voltageReferenceLpfDefaultOption;
        voltageRangeIdx = voltageReferenceLpfRange;
        return Success;
    }
    else {
        voltageRangeIdx = -1;
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::hasSelectStimulusChannel(bool &selectStimulusChannelFlag, bool &singleChannelSSCFlag) {
    selectStimulusChannelFlag = this->selectStimulusChannelFlag;
    singleChannelSSCFlag = this->singleChannelSSCFlag;
    return Success;
}

ErrorCodes_t MessageDispatcher::hasDigitalOffsetCompensation(bool &digitalOffsetCompensationFlag, bool &singleChannelDOCFlag, bool &selectableDOCAutostopFlag) {
    digitalOffsetCompensationFlag = this->digitalOffsetCompensationFlag;
    singleChannelDOCFlag = this->singleChannelDOCFlag;
    selectableDOCAutostopFlag = this->selectableDOCAutostopFlag;
    return Success;
}

ErrorCodes_t MessageDispatcher::hasZap(bool &zappableDeviceFlag, bool &singleChannelZapFlag) {
    zappableDeviceFlag = this->zappableDeviceFlag;
    singleChannelZapFlag = this->singleChannelZapFlag;
    return Success;
}

ErrorCodes_t MessageDispatcher::hasChannelOn(bool &channelOnFlag, bool &singleChannelOnFlag) {
    channelOnFlag = this->channelOnFlag;
    singleChannelOnFlag = this->singleChannelOnFlag;
    return Success;
}

ErrorCodes_t MessageDispatcher::getSwitchedOnChannels(uint32_t &channelsMask) {
    if (singleChannelOnFlag) {
        channelsMask = 0;
        for (unsigned int idx = 0; idx < currentChannelsNum; idx++) {
            channelsMask |= (channelOnStates[idx] ? (uint32_t)1 : 0) << idx;
        }
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::hasDigitalOffsetCompensationReset() {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (digitalOffsetCompensationResetFlag) {
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::hasDigitalOutput() {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (digOutImplementedFlag) {
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::hasDigitalInputSynchronization() {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (digInSyncImplementedFlag) {
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::hasFrontEndResetDenoiser() {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (ferdImplementedFlag) {
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::getLiquidJunctionControl(CompensationControl_t &control) {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (liquidJunctionControl.implemented) {
        control = liquidJunctionControl;
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::getProtocolList(vector <string> &names, vector <string> &images, vector <vector <uint16_t>> &voltages, vector <vector <uint16_t>> &times, vector <vector <uint16_t>> &slopes, vector <vector <uint16_t>> &frequencies, vector <vector <uint16_t>> &adimensionals) {
    names = protocolsNames;
    images = protocolsImages;
    voltages = protocolsAvailableVoltages;
    times = protocolsAvailableTimes;
    slopes = protocolsAvailableSlopes;
    frequencies = protocolsAvailableFrequencies;
    adimensionals = protocolsAvailableAdimensionals;
    return Success;
}

ErrorCodes_t MessageDispatcher::getTriangularProtocolIdx(uint16_t &idx) {
    if (triangularProtocolIdx > 0) {
        /*! Protocol 0 is always the VHold */
        idx = triangularProtocolIdx;
        return Success;
    }
    else {
        idx = 0;
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getSealTestProtocolIdx(uint16_t &idx) {
    if (sealTestProtocolIdx > 0) {
        /*! Protocol 0 is always the VHold */
        idx = sealTestProtocolIdx;
        return Success;
    }
    else {
        idx = 0;
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getProtocolVoltage(vector <string> &voltageNames, vector <RangedMeasurement_t> &ranges, vector <Measurement_t> &defaultValues) {
    voltageNames = protocolVoltageNames;
    ranges = protocolVoltageRanges;
    defaultValues = protocolVoltageDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getProtocolTime(vector <string> &timeNames, vector <RangedMeasurement_t> &ranges, vector <Measurement_t> &defaultValues) {
    timeNames = protocolTimeNames;
    ranges = protocolTimeRanges;
    defaultValues = protocolTimeDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getProtocolSlope(vector <string> &slopeNames, vector <RangedMeasurement_t> &ranges, vector <Measurement_t> &defaultValues) {
    slopeNames = protocolSlopeNames;
    ranges = protocolSlopeRanges;
    defaultValues = protocolSlopeDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getProtocolFrequency(vector <string> &frequencyNames, vector <RangedMeasurement_t> &ranges, vector <Measurement_t> &defaultValues) {
    frequencyNames = protocolFrequencyNames;
    ranges = protocolFrequencyRanges;
    defaultValues = protocolFrequencyDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getProtocolAdimensional(vector <string> &adimensionalNames, vector <RangedMeasurement_t> &ranges, vector <Measurement_t> &defaultValues) {
    adimensionalNames = protocolAdimensionalNames;
    ranges = protocolAdimensionalRanges;
    defaultValues = protocolAdimensionalDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageOffsetControls(RangedMeasurement_t &voltageRange) {
    if (!voltageOffsetControlImplemented) {
        return ErrorFeatureNotImplemented;
    }
    voltageRange = voltageOffsetRange;
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageRampOffsetControls(std::vector <RangedMeasurement_t> &voltageRanges, RangedMeasurement_t &durationRange) {
    if (vInitRampOffsetCoders.empty()) {
        return ErrorFeatureNotImplemented;
    }
    voltageRanges = protocolVoltageRanges;
    durationRange = rampTimeRange;
    return Success;
}

ErrorCodes_t MessageDispatcher::getVoltageReferenceRampOffsetControls(std::vector <RangedMeasurement_t> &voltageRanges, RangedMeasurement_t &durationRange) {
    if (vRefInitRampOffsetCoders.empty()) {
        return ErrorFeatureNotImplemented;
    }
    voltageRanges = voltageReferenceRangesArray;
    durationRange = refRampTimeRange;
    return Success;
}

ErrorCodes_t MessageDispatcher::getInsertionPulseControls(RangedMeasurement_t &voltageRange, RangedMeasurement_t &durationRange) {
    if (insertionPulseImplemented) {
        voltageRange = insertionPulseVoltageRange;
        durationRange = insertionPulseDurationRange;
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::hasReferencePulseControls(bool &referencePulseImplemented, bool &overrideReferencePulseImplemented) {
    referencePulseImplemented = this->referencePulseImplemented;
    overrideReferencePulseImplemented = this->overrideReferencePulseImplemented;
    if (referencePulseImplemented) {
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getReferencePulseControls(RangedMeasurement_t &voltageRange, RangedMeasurement_t &durationRange) {
    if (referencePulseImplemented) {
        voltageRange = referencePulseVoltageRange;
        durationRange = referencePulseDurationRange;
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::hasReferencePulseTrainControls(bool &referencePulseImplemented, bool &overrideReferencePulseImplemented) {
    referencePulseImplemented = this->referencePulseTrainImplemented;
    overrideReferencePulseImplemented = this->overrideReferencePulseImplemented;
    if (referencePulseImplemented) {
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getReferencePulseTrainControls(RangedMeasurement_t &voltageRange, RangedMeasurement_t &durationRange, RangedMeasurement_t &periodRange, uint16_t &pulsesNumber) {
    if (referencePulseTrainImplemented) {
        voltageRange = referencePulseVoltageRange;
        durationRange = referencePulseDurationRange;
        periodRange = referencePulsePeriodRange;
        pulsesNumber = referencePulseNumber;
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getEdhFormat(string &format) {
    format = edhFormat;
    return Success;
}

ErrorCodes_t MessageDispatcher::getRawDataFilterCutoffFrequency(RangedMeasurement_t &range, Measurement_t &defaultValue) {
    range = rawDataFilterCutoffFrequencyRange;
    defaultValue = rawDataFilterCutoffFrequencyDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getLedsNumber(uint16_t &ledsNumber) {
    ErrorCodes_t ret = (ledsNum > 0 ? Success : ErrorFeatureNotImplemented);
    ledsNumber = ledsNum;
    return ret;
}

ErrorCodes_t MessageDispatcher::getLedsColors(vector <uint32_t> &ledsColors) {
    ledsColors = ledsColorsArray;
    return Success;
}

ErrorCodes_t MessageDispatcher::getFastReferencePulseProtocolWave1Range(RangedMeasurement_t &voltageRange, RangedMeasurement_t &timeRange, uint16_t &nPulse) {
    if (fastPulseProtocolImplementatedFlag || fastPulseTrainProtocolImplementatedFlag) {
        voltageRange = fastPulseW1VoltageRange;
        timeRange = fastPulseW1TimeRange;
        nPulse = fastPulseW1num;
        return Success;

    } else {
        return ErrorCommandNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getFastReferencePulseProtocolWave2Range(RangedMeasurement_t &voltageRange, RangedMeasurement_t &timeRange, RangedMeasurement_t &durationRange, uint16_t &nPulse) {
    if (fastPulseProtocolImplementatedFlag) {
        voltageRange = fastPulseW2VoltageRange;
        timeRange = fastPulseW2TimeRange;
        durationRange = fastPulseW2DurationRange;
        nPulse = fastPulseW2num;
        return Success;

    } else {
        return ErrorCommandNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getFastReferencePulseTrainProtocolWave2Range(RangedMeasurement_t &voltageRange, RangedMeasurement_t &timeRange, RangedMeasurement_t &durationRange, RangedMeasurement_t &periodRange, uint16_t &pulsesPerTrain, uint16_t &nTrains) {
    if (fastPulseTrainProtocolImplementatedFlag) {
        voltageRange = fastPulseW2VoltageRange;
        timeRange = fastPulseW2TimeRange;
        durationRange = fastPulseW2DurationRange;
        periodRange = fastPulseW2PeriodRange;
        pulsesPerTrain = referencePulseNumber;
        nTrains = fastPulseW2num;
        return Success;

    } else {
        return ErrorCommandNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::setCalibrationMode(bool calibModeFlag) {
    if (calibrationEeprom == nullptr) {
        return ErrorEepromNotConnected;
    }
    if (calibrationModeFlag == calibModeFlag) {
        return Success;
    }
    if (calibModeFlag) {
        stopConnectionFlag = true;
        this->joinCommunicationThreads();

        this->stopCommunication();

        calibrationEeprom->openConnection(deviceId+spiChannel);
        fwLoadedFlag = false;
    }
    else {
        calibrationEeprom->closeConnection();

        auto ret = this->startCommunication();
        if (ret != Success) {
            return ret;
        }
        stopConnectionFlag = false;
        this->createCommunicationThreads();
        this->resetDevice();
        this->stackOutgoingMessage(txStatus);
    }
    calibrationModeFlag = calibModeFlag;
    return Success;
}

ErrorCodes_t MessageDispatcher::getCalibrationEepromSize(uint32_t &size) {
    if (calibrationEeprom == nullptr) {
        size = 0;
        return ErrorEepromNotConnected;
    }
    size = calibrationEeprom->getMemorySize();
    return Success;
}


ErrorCodes_t MessageDispatcher::writeCalibrationEeprom(std::vector <uint32_t> value, std::vector <uint32_t> address, std::vector <uint32_t> size) {
    if (calibrationEeprom == nullptr || !calibrationModeFlag) {
        return ErrorEepromNotConnected;
    }

    uint32_t prevValue;
    unsigned char eepromBuffer[4];
    for (unsigned int itemIdx = 0; itemIdx < value.size(); itemIdx++) {
        calibrationEeprom->readBytes(eepromBuffer, address[itemIdx], size[itemIdx]);
        prevValue = 0;
        for (uint32_t bufferIdx = 0; bufferIdx < size[itemIdx]; bufferIdx++) {
            prevValue <<= 8;
            prevValue += static_cast <uint32_t> (eepromBuffer[bufferIdx]);
        }

        if (prevValue != value[itemIdx]) {
            /*! Write only if the existing value is different from the new one */
            for (uint32_t bufferIdx = 0; bufferIdx < size[itemIdx]; bufferIdx++) {
                eepromBuffer[size[itemIdx]-bufferIdx-1] = value[itemIdx] & 0x000000FF;
                value[itemIdx] >>= 8;
            }

            calibrationEeprom->writeBytes(eepromBuffer, address[itemIdx], size[itemIdx]);
        }
    }
    return Success;
}

ErrorCodes_t MessageDispatcher::readCalibrationEeprom(std::vector <uint32_t> &value, std::vector <uint32_t> address, std::vector <uint32_t> size) {
    if (calibrationEeprom == nullptr || !calibrationModeFlag) {
        return ErrorEepromNotConnected;
    }

    if (value.size() != address.size()) {
        value.resize(address.size());
    }

    unsigned char eepromBuffer[4];
    for (unsigned int itemIdx = 0; itemIdx < value.size(); itemIdx++) {
        calibrationEeprom->readBytes(eepromBuffer, address[itemIdx], size[itemIdx]);

        value[itemIdx] = 0;
        for (uint32_t bufferIdx = 0; bufferIdx < size[itemIdx]; bufferIdx++) {
            value[itemIdx] <<= 8;
            value[itemIdx] += static_cast <uint32_t> (eepromBuffer[bufferIdx]);
        }
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::getCustomTriggers(vector <string> &customTriggers) {
    if (customTriggersNum == 0) {
        return ErrorFeatureNotImplemented;
    }
    customTriggers = customTriggersNames;
    return Success;
}

ErrorCodes_t MessageDispatcher::getCustomFlags(vector <string> &customFlags, vector <bool> &customFlagsDefault) {
    if (customFlagsNum == 0) {
        return ErrorFeatureNotImplemented;
    }
    customFlags = customFlagsNames;
    customFlagsDefault = this->customFlagsDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getCustomOptions(std::vector <std::string> &customOptions, std::vector <std::vector <std::string>> &customOptionsDescriptions, std::vector <uint16_t> &customOptionsDefault) {
    if (customOptionsNum == 0) {
        return ErrorFeatureNotImplemented;
    }
    customOptions = customOptionsNames;
    customOptionsDescriptions = this->customOptionsDescriptions;
    customOptionsDefault = this->customOptionsDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::getCustomDoubles(vector <string> &customDoubles, vector <RangedMeasurement_t> &customDoublesRanges, vector <double> &customDoublesDefault) {
    if (customDoublesNum == 0) {
        return ErrorFeatureNotImplemented;
    }
    customDoubles = customDoublesNames;
    customDoublesRanges = this->customDoublesRanges;
    customDoublesDefault = this->customDoublesDefault;
    return Success;
}

ErrorCodes_t MessageDispatcher::hasNanionTemperatureController() {
    if (nanionTemperatureControllerFlag) {
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getTemperatureControllerRange(int &, int &) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::hasWasherControls() {
    if (washerControlFlag) {
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getWasherSpeedRange(RangedMeasurement_t &) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::getWasherStatus(WasherStatus_t &, WasherError_t &) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::getWasherPresetSpeeds(vector <int8_t> &) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::hasCFastCompensation() {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (cFastCompensationControl.implemented) {
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::getCFastCompensationOptions(vector <string> &options) {
    if (cFastCompensationOptions.size() > 0) {
        options = cFastCompensationOptions;
        return Success;

    } else {
        return ErrorFeatureNotImplemented;
    }
}

ErrorCodes_t MessageDispatcher::getCFastCapacitanceControl(CompensationControl_t &control) {
    ErrorCodes_t ret = ErrorFeatureNotImplemented;
    if (cFastCompensationControl.implemented) {
        control = cFastCompensationControl;
        ret = Success;
    }
    return ret;
}

ErrorCodes_t MessageDispatcher::hasTtlPulseTrain() {
    if (!ttlPulseTrainImplementedFlag) {
        return ErrorFeatureNotImplemented;
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::updateVoltageOffsetCompensations(vector <Measurement_t> &) {
    return ErrorFeatureNotImplemented;
}

ErrorCodes_t MessageDispatcher::updateTemperatureReading(std::vector <Measurement_t> &) {
    return ErrorFeatureNotImplemented;
}

/*********************\
 *  Private methods  *
\*********************/

ErrorCodes_t MessageDispatcher::getDeviceType(DeviceTuple_t tuple, DeviceTypes_t &type) {
    bool deviceFound = false;
    for (unsigned int mappingIdx = 0; mappingIdx < deviceTupleMapping.size(); mappingIdx++) {
        if (tuple.version == deviceTupleMapping[mappingIdx][0] &&
                tuple.subversion == deviceTupleMapping[mappingIdx][1] &&
                tuple.fwVersion == deviceTupleMapping[mappingIdx][2]) {
            type = (DeviceTypes_t)deviceTupleMapping[mappingIdx][3];
            deviceFound = true;
            break;
        }
    }

    if (deviceFound) {
        return Success;

    } else {
        return ErrorDeviceTypeNotRecognized;
    }
}

ErrorCodes_t MessageDispatcher::startCommunication() {
    /*! Initialize the ftdi Rx handle */
    ftdiRxHandle = new FT_HANDLE;

    ErrorCodes_t ret = this->initFtdiChannel(ftdiRxHandle, rxChannel);
    if (ret != Success) {
        return ret;
    }

    txMsgBufferWriteOffset = 0;
    txMsgBufferReadLength = 0;

    bufferReadOffset = 0;
    bufferWriteOffset = 0;
    bytesReadFromDriver = 0;

    if (rxChannel == txChannel) {
        ftdiTxHandle = ftdiRxHandle;
        return ret;

    }
    /*! Initialize the ftdi Tx handle */
    ftdiTxHandle = new FT_HANDLE;

    return this->initFtdiChannel(ftdiTxHandle, txChannel);
}

ErrorCodes_t MessageDispatcher::stopCommunication() {
    FT_STATUS ftRet;
    if (ftdiRxHandle != nullptr) {
        ftRet = Ftd2xxWrapper::FTW_Close(* ftdiRxHandle);
        if (ftRet != FT_OK) {
            return ErrorDeviceDisconnectionFailed;
        }
        delete ftdiRxHandle;
        ftdiRxHandle = nullptr;
        if (txChannel == rxChannel) {
            ftdiTxHandle = nullptr;
        }
    }

    if (ftdiTxHandle != nullptr) {
        if (rxChannel != txChannel) {
            FT_STATUS ftRet;
            ftRet = Ftd2xxWrapper::FTW_Close(* ftdiTxHandle);
            if (ftRet != FT_OK) {
                return ErrorDeviceDisconnectionFailed;
            }
        }
        delete ftdiTxHandle;
        ftdiTxHandle = nullptr;
    }

    return Success;
}

ErrorCodes_t MessageDispatcher::connect(FtdiEeprom * ftdiEeprom) {
    if (connected) {
        return ErrorDeviceAlreadyConnected;
    }

    connected = true;
    ErrorCodes_t ret;

    this->ftdiEeprom = ftdiEeprom;

    ret = startCommunication();
    if (ret != Success) {
        return ret;
    }

    /*! Calculate the LSB noise vector */
    this->initializeLsbNoise();

    this->initializeCompensations();

    this->initializeFerdMemory();

    stopConnectionFlag = false;

    this->setRawDataFilter({30.0, UnitPfxKilo, "Hz"}, true, false);

    this->createCommunicationThreads();

    this->resetDevice();
    this_thread::sleep_for(chrono::milliseconds(10));

    /*! Initialize device */
    this->initializeDevice();
    this->stackOutgoingMessage(txStatus);

    this_thread::sleep_for(chrono::milliseconds(10));

    return ret;
}

ErrorCodes_t MessageDispatcher::init() {
    outputDataArray = new (nothrow) uint16_t [ER4CL_DATA_ARRAY_SIZE];
    if (outputDataArray == nullptr) {
        return ErrorInitializationFailed;
    }

    outputUnfilteredDataArray = new (nothrow) uint16_t [ER4CL_DATA_ARRAY_SIZE];
    if (outputUnfilteredDataArray == nullptr) {
        return ErrorInitializationFailed;
    }

    readDataBuffer = new (std::nothrow) unsigned char[FTD_RX_BUFFER_SIZE];
    if (readDataBuffer == nullptr) {
        return ErrorInitializationFailed;
    }

    outputDataBuffer = new (std::nothrow) uint16_t * [ER4CL_OUTPUT_BUFFER_SIZE];
    if (outputDataBuffer == nullptr) {
        return ErrorInitializationFailed;
    }

    outputDataBuffer[0] = new (std::nothrow) uint16_t[ER4CL_OUTPUT_BUFFER_SIZE*totalChannelsNum];
    if (outputDataBuffer == nullptr) {
        return ErrorInitializationFailed;
    }
    for (int packetIdx = 1; packetIdx < ER4CL_OUTPUT_BUFFER_SIZE; packetIdx++) {
        outputDataBuffer[packetIdx] = outputDataBuffer[0]+((int)totalChannelsNum)*packetIdx;
    }

    outputUnfiteredDataBuffer = new (std::nothrow) uint16_t * [ER4CL_OUTPUT_BUFFER_SIZE];
    if (outputUnfiteredDataBuffer == nullptr) {
        return ErrorInitializationFailed;
    }

    outputUnfiteredDataBuffer[0] = new (std::nothrow) uint16_t[ER4CL_OUTPUT_BUFFER_SIZE*totalChannelsNum];
    if (outputUnfiteredDataBuffer == nullptr) {
        return ErrorInitializationFailed;
    }
    for (int packetIdx = 1; packetIdx < ER4CL_OUTPUT_BUFFER_SIZE; packetIdx++) {
        outputUnfiteredDataBuffer[packetIdx] = outputUnfiteredDataBuffer[0]+((int)totalChannelsNum)*packetIdx;
    }

    lsbNoiseArray = new (std::nothrow) double[LSB_NOISE_ARRAY_SIZE];
    if (lsbNoiseArray == nullptr) {
        return ErrorInitializationFailed;
    }

    txMsgBuffer = new (std::nothrow) vector <uint8_t>[FTD_TX_MSG_BUFFER_SIZE];
    if (txMsgBuffer == nullptr) {
        return ErrorInitializationFailed;
    }

    txRawBuffer = new (std::nothrow) uint8_t[txDataBytes];
    if (txRawBuffer == nullptr) {
        return ErrorInitializationFailed;
    }

    if (debugLevelEnabled(DebugLevelTx)) {
        if (txFid == nullptr) {
            createDebugFile(txFid, "er4CommLib_tx");
        }
    }

    if (debugLevelEnabled(DebugLevelRxRaw)) {
        if (rxRawFid == nullptr) {
            createDebugFile(rxRawFid, "er4CommLib_rxRaw");
        }
    }

    std::string spiChannelStr = deviceId+spiChannel;

    calibrationEeprom = new FtdiCalibrationEeprom();

    this->computeMinimumPacketNumber();

    this->initializeRawDataFilterVariables();

    return Success;
}

ErrorCodes_t MessageDispatcher::deinit() {
    if (outputDataArray != nullptr) {
        delete [] outputDataArray;
        outputDataArray = nullptr;
    }

    if (outputUnfilteredDataArray != nullptr) {
        delete [] outputUnfilteredDataArray;
        outputUnfilteredDataArray = nullptr;
    }

    if (readDataBuffer != nullptr) {
        delete [] readDataBuffer;
        readDataBuffer = nullptr;
    }

    if (outputDataBuffer != nullptr) {
        if (outputDataBuffer[0] != nullptr) {
            delete [] outputDataBuffer[0];
            outputDataBuffer[0] = nullptr;
        }
        delete [] outputDataBuffer;
        outputDataBuffer = nullptr;
    }

    if (outputUnfiteredDataBuffer != nullptr) {
        if (outputUnfiteredDataBuffer[0] != nullptr) {
            delete [] outputUnfiteredDataBuffer[0];
            outputUnfiteredDataBuffer[0] = nullptr;
        }
        delete [] outputUnfiteredDataBuffer;
        outputUnfiteredDataBuffer = nullptr;
    }

    if (lsbNoiseArray != nullptr) {
        delete [] lsbNoiseArray;
        lsbNoiseArray = nullptr;
    }

    if (txMsgBuffer != nullptr) {
        delete [] txMsgBuffer;
        txMsgBuffer = nullptr;
    }

    if (txRawBuffer != nullptr) {
        delete [] txRawBuffer;
        txRawBuffer = nullptr;
    }

    if (iirX != nullptr) {
        for (unsigned int channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
            delete [] iirX[channelIdx];
        }
        delete [] iirX;
        iirX = nullptr;
    }

    if (iirY != nullptr) {
        for (unsigned int channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
            delete [] iirY[channelIdx];
        }
        delete [] iirY;
        iirY = nullptr;
    }

    if (debugLevelEnabled(DebugLevelTx)) {
        fclose(txFid);
        txFid = nullptr;
    }

    if (debugLevelEnabled(DebugLevelRxRaw)) {
        fclose(rxRawFid);
        rxRawFid = nullptr;
    }

    if (calibrationEeprom != nullptr) {
        delete calibrationEeprom;
        calibrationEeprom = nullptr;
    }

    return Success;
}

void MessageDispatcher::joinCommunicationThreads() {
    if (threadsStarted) {
        txThread.join();
        rxThread.join();
        threadsStarted = false;
    }
}

void MessageDispatcher::createCommunicationThreads() {
    if (!threadsStarted) {
        rxThread = thread(&MessageDispatcher::readDataFromDevice, this);

        txThread = thread(&MessageDispatcher::sendCommandsToDevice, this);
        threadsStarted = true;
    }
}

ErrorCodes_t MessageDispatcher::initFtdiChannel(FT_HANDLE * handle, char channel) {
    FT_STATUS ftRet;

    string communicationSerialNumber = deviceId+channel;

    /*! Opens the device */
    ftRet = Ftd2xxWrapper::FTW_OpenEx((PVOID)communicationSerialNumber.c_str(), FT_OPEN_BY_SERIAL_NUMBER, handle);
    if (ftRet != FT_OK) {
        return ErrorDeviceConnectionFailed;
    }

    if (syncFtdiFlag) {
        ftRet = Ftd2xxWrapper::FTW_SetBitMode(* handle, 0x00, 0x00);
        if (ftRet != FT_OK) {
            printf("FT_SetBitMode FAILED\n");
            Ftd2xxWrapper::FTW_Close(* handle);
            return ErrorFtdiConfigurationFailed;
        }

        this_thread::sleep_for(chrono::milliseconds(10));

        ftRet = Ftd2xxWrapper::FTW_SetBitMode(* handle, 0x00, 0x40);
        if (ftRet != FT_OK) {
            printf("FT_SetBitMode FAILED\n");
            Ftd2xxWrapper::FTW_Close(* handle);
            return ErrorFtdiConfigurationFailed;
        }
    }

    /*! Sets latency */
    ftRet = Ftd2xxWrapper::FTW_SetLatencyTimer(* handle, 2); /*!< ms */
    if (ftRet != FT_OK) {
        Ftd2xxWrapper::FTW_Close(* handle);
        return ErrorFtdiConfigurationFailed;
    }

    /*! Sets transfers size to */
    if (syncFtdiFlag) {
        ftRet = Ftd2xxWrapper::FTW_SetUSBParameters(* handle, 0x10000, 0x10000);
        if (ftRet != FT_OK) {
            Ftd2xxWrapper::FTW_Close(* handle);
            return ErrorFtdiConfigurationFailed;
        }

        ftRet = Ftd2xxWrapper::FTW_SetFlowControl(* handle, FT_FLOW_RTS_CTS, 0, 0);
        if (ftRet != FT_OK) {
            Ftd2xxWrapper::FTW_Close(* handle);
            return ErrorFtdiConfigurationFailed;
        }
    }
    else {
        ftRet = Ftd2xxWrapper::FTW_SetUSBParameters(* handle, 4096, 4096);
        if (ftRet != FT_OK) {
            Ftd2xxWrapper::FTW_Close(* handle);
            return ErrorFtdiConfigurationFailed;
        }
    }

    /*! Purges buffers */
    ftRet = Ftd2xxWrapper::FTW_Purge(* handle, FT_PURGE_RX | FT_PURGE_TX);
    if (ftRet != FT_OK) {
        Ftd2xxWrapper::FTW_Close(* handle);
        return ErrorFtdiConfigurationFailed;
    }

    if (channel == rxChannel) {
        if (ftRet != FT_OK) {
            Ftd2xxWrapper::FTW_Close(* handle);
            return ErrorFtdiConfigurationFailed;
        }
    }

    return Success;
}

void MessageDispatcher::initializeDevice() {
    this->setVoltageStimulusLpf(0, false);
    this->setVoltageReferenceLpf(0, false);

    this->selectVoltageProtocol(defaultProtocol);

    for (unsigned int voltageIdx = 0; voltageIdx < protocolVoltagesNum; voltageIdx++) {
        this->setProtocolVoltage(voltageIdx, protocolVoltageDefault[voltageIdx], false);
    }

    for (unsigned int timeIdx = 0; timeIdx < protocolTimesNum; timeIdx++) {
        this->setProtocolTime(timeIdx, protocolTimeDefault[timeIdx], false);
    }

    for (unsigned int slopeIdx = 0; slopeIdx < protocolSlopesNum; slopeIdx++) {
        this->setProtocolSlope(slopeIdx, protocolSlopeDefault[slopeIdx], false);
    }

    for (unsigned int frequencyIdx = 0; frequencyIdx < protocolFrequenciesNum; frequencyIdx++) {
        this->setProtocolFrequency(frequencyIdx, protocolFrequencyDefault[frequencyIdx], false);
    }

    for (unsigned int adimensionalIdx = 0; adimensionalIdx < protocolAdimensionalsNum; adimensionalIdx++) {
        this->setProtocolAdimensional(adimensionalIdx, protocolAdimensionalDefault[adimensionalIdx], false);
    }

    this->applyDacExt({0.0, UnitPfxNone, "V"}, false);
}

void MessageDispatcher::remapProtocolParameters() {
    /*! No parameters to remap in general */
}

void MessageDispatcher::initializeLsbNoise(bool nullValues) {
    if (nullValues) {
        /*! By default there is no added noise  */
        for (int32_t i = 0; i < LSB_NOISE_ARRAY_SIZE; i++) {
            lsbNoiseArray[i] = 0.0;
        }

    } else {
        mt19937 mtRng((uint32_t)time(nullptr));
        double den = (double)0xFFFFFFFF;
        for (int32_t i = 0; i < LSB_NOISE_ARRAY_SIZE; i++) {
            lsbNoiseArray[i] = ((double)mtRng())/den-0.5;
        }
    }
}

void MessageDispatcher::initializeCompensations() {
    for (uint16_t compensationIdx = 0; compensationIdx < CompensationsNum; compensationIdx++) {
        /*! Assuming patch devices always have the same number of voltage and current channels */
        compensationsEnabledArray[compensationIdx].resize(currentChannelsNum);
        for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
            compensationsEnabledArray[compensationIdx][channelIdx] = false;
        }
    }

    cFastCapacitance.resize(currentChannelsNum);
    cFastCompensationFlag.resize(currentChannelsNum);

    for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
        cFastCapacitance[channelIdx] = 0.0;
        cFastCompensationFlag[channelIdx] = false;
    }
}

void MessageDispatcher::processCurrentData(uint16_t channelIdx, uint16_t &x, uint16_t &unfilteredX) {
    double xFlt = (double)((int16_t)x);
    xFlt = this->frontEndResetDenoise(channelIdx, xFlt);
    unfilteredX = (uint16_t)((int16_t)xFlt);
    xFlt = this->applyFilter(channelIdx, xFlt);
    xFlt = round(xFlt > SHORT_MAX ? SHORT_MAX : (xFlt < SHORT_MIN ? SHORT_MIN : xFlt));
    x = (uint16_t)((int16_t)xFlt);
}

void MessageDispatcher::initializeFerdMemory() {
    ferdY.resize(totalChannelsNum);
    ferdY0.resize(totalChannelsNum);
    ferdM.resize(totalChannelsNum);

    for (unsigned int channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
        ferdY[channelIdx].resize(maxFerdSize);
    }
}

void MessageDispatcher::setFerdParameters() {
    /*! This are just the steps common to all devices, this method should be overriden for the front en reset denoiser to work properly */
    ferdIdx = 0;
    ferdD = 1.0/(double)ferdL;

    for (unsigned int channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
        ferdM[channelIdx] = 0.0;
        for (unsigned int idx = 0; idx < ferdL; idx++) {
            ferdY[channelIdx][idx] = 0.0;
        }
    }
}

double MessageDispatcher::frontEndResetDenoise(uint16_t channelIdx, double x) {
    if (ferdFlag & !ferdInhibition) {
        /*! Store previous noise estimate value */
        ferdY0[channelIdx] = ferdY[channelIdx][ferdIdx];

        /*! Update noise estimate */
        ferdY[channelIdx][ferdIdx] += (x-ferdY[channelIdx][ferdIdx])*ferdK;

        /*! Update noise estimate baseline */
        ferdM[channelIdx] += (ferdY[channelIdx][ferdIdx]-ferdY0[channelIdx])*ferdD;

        /*! Remove noise estimate and add baseline back */
        return x-ferdY[channelIdx][ferdIdx]+ferdM[channelIdx];

    } else {
        return x;
    }
}

void MessageDispatcher::readDataFromDevice() {
    stopConnectionFlag = false;

    /*! Declare variables to store FTDI functions results */
    FT_STATUS result;
    unsigned long availableFrames; /*!< Number of packets available in RX queue */
    DWORD readResult;
    DWORD ftdiQueuedBytes;
    unsigned int bytesToEnd;

    /*! Declare variables to manage buffers indexing */
    unsigned int syncOffset; /*!< Index used to check the sync word */
    unsigned int lastSyncOffset; /*! Last position in which a sync word was found: used to track back when synchronization is lost */
    uint32_t candidateSync;
    int availableBufferIdx; /*! Index used to search sync words: relative to last write offset */
    int lastSyncIdx; /*!< Last index for which a sync word was found */
    unsigned int okFrames; /*! Number of frames correctly identified within 2 syncwords that can be analyzed */
    int availableBytes; /*! Number of bytes available for analysis */

    unique_lock <mutex> readDataMtxLock(readDataMtx);
    readDataMtxLock.unlock();

    int readFrameNumberTries = 0;

    while (!stopConnectionFlag) {
        /******************\
         *  Reading part  *
        \******************/

        /*! Read queue status to check the number of available bytes */
        result = Ftd2xxWrapper::FTW_GetQueueStatus(* ftdiRxHandle, &ftdiQueuedBytes);
        if (result != FT_OK) {
            this_thread::sleep_for(chrono::milliseconds(100));
            continue;
        }

        /*! Computes the number of available packets */
        availableFrames = ftdiQueuedBytes/(unsigned long)readFrameLength;
        if (ftdiQueuedBytes > 0) {
            fwLoadedFlag = true;
        }

        /*! If there are not enough frames wait for a minimum frame number,
         *  the ftdi driver will wait for that to decrease overhead */
        if (availableFrames < minReadFrameNumber && readFrameNumberTries < minReadFrameNumberTries) {
            readFrameNumberTries++;
            this_thread::sleep_for(chrono::microseconds(fewFramesSleep));
            continue;
        }

        if (readFrameNumberTries >= minReadFrameNumberTries) {
            /*! Not receiving data. Reset the buffer and purge the USB FIFO */
            readFrameNumberTries = 0;
            bufferReadOffset = bufferWriteOffset;
            bytesReadFromDriver = 0;
            Ftd2xxWrapper::FTW_Purge(* ftdiRxHandle, FT_PURGE_RX);
            exitOnSyncWord = false;
            continue;
        }
        readFrameNumberTries = 0;
        /*! Cap bytes to read so that we do not try to read more than is available on the internal buffer */
        if (ftdiQueuedBytes+bytesReadFromDriver >= FTD_RX_BUFFER_SIZE) {
            ftdiQueuedBytes = FTD_RX_BUFFER_SIZE-bytesReadFromDriver;
        }

        /*! Reads the data */
        bytesToEnd = FTD_RX_BUFFER_SIZE-bufferWriteOffset;
        if (ftdiQueuedBytes > bytesToEnd) {
            result = Ftd2xxWrapper::FTW_Read(* ftdiRxHandle, readDataBuffer+bufferWriteOffset, bytesToEnd, &readResult);
        }
        else {
            result = Ftd2xxWrapper::FTW_Read(* ftdiRxHandle, readDataBuffer+bufferWriteOffset, ftdiQueuedBytes, &readResult);
        }

        if ((result != FT_OK) || (readResult == 0)) {
            continue; /*! \todo FCON Notify to user? */
        }

        if (debugLevelEnabled(DebugLevelRxRaw)) {
            fwrite(readDataBuffer+bufferWriteOffset, sizeof(unsigned char), readResult, rxRawFid);
            fflush(rxRawFid);
        }

        /******************\
         *  Parsing part  *
        \******************/

        /*! Extracts a pointer to the buffer */
        bufferWriteOffset = (bufferWriteOffset+readResult)&FTD_RX_BUFFER_MASK;

        /*! Before storing the data to the output buffer wait for a least minStoreFrameNumber frames */
        bytesReadFromDriver += readResult;
        if (bytesReadFromDriver/(unsigned long)readFrameLength < minStoreFrameNumber) {
            continue;
        }

        candidateSync = 0;
        lastSyncIdx = 0;
        okFrames = 0;
        availableBytes = (int)bytesReadFromDriver;
        FtdBufferAnalaysisStatus_t status;

        if (exitOnSyncWord) {
            availableBufferIdx = 0;
            syncOffset = (bufferReadOffset+(unsigned int)FTD_RX_SYNC_WORD_SIZE)&FTD_RX_BUFFER_MASK;
            status = FtdStatusHeaderFound;

        } else {
            availableBufferIdx = -1;
            syncOffset = bufferReadOffset;
            status = FtdStatusLookingForHeader;
        }

        lastSyncOffset = syncOffset;

        /*! This loop alternates 2 loops:
         *  the first looks for a sync word one byte at a time when synchronization is lost (hopefully rarely executed)
         *  the second looks for sync words one packet at a time while synchronization is kept */
        while (status != FtdStatusBufferFinished) {
            if (status == FtdStatusLookingForHeader) {
                /*! Resynchronization loop */

                /*! Preloads FTD_RX_SYNC_WORD_SIZE-1 bytes in candidateSync */
                for (int syncByte = 0; syncByte < FTD_RX_SYNC_WORD_SIZE-1; syncByte++) {
                    candidateSync = ((candidateSync << 8) & 0xFFFFFF00)+(readDataBuffer[syncOffset] & 0xFF);
                    syncOffset = (syncOffset+1)&FTD_RX_BUFFER_MASK;
                }

                while ((candidateSync != rxSyncWord) && (availableBufferIdx+FTD_RX_SYNC_WORD_SIZE <= availableBytes)) {
                    /*! Shifts the candidate syncword and adds a new byte */
                    candidateSync = ((candidateSync << 8) & 0xFFFFFF00)+(readDataBuffer[syncOffset] & 0xFF);
                    syncOffset = (syncOffset+1)&FTD_RX_BUFFER_MASK;
                    availableBufferIdx++;
                }

                if (candidateSync == rxSyncWord) {
                    /*! If loop exited on sync word found move to second loop */
                    lastSyncIdx = availableBufferIdx;
                    lastSyncOffset = syncOffset;
                    bufferReadOffset = syncOffset-(unsigned int)FTD_RX_SYNC_WORD_SIZE;
                    status = FtdStatusHeaderFound;

                } else {
                    /*! If loop did not exit on sync word the buffer has finished... */

                    /*! Lets the next call to this function know this did not return on a sync word found,... */
                    exitOnSyncWord = false;

                    /*! Updates bufferReadOffset to exclude bytes analyzed without finding a sync word... */
                    bufferReadOffset = ((unsigned int)(((int)bufferReadOffset)+availableBufferIdx-lastSyncIdx))&FTD_RX_BUFFER_MASK;

                    /*! And returns */
                    status = FtdStatusBufferFinished;
                }
            }

            while (status == FtdStatusHeaderFound) {
                /*! Synchronized loop */

                if (availableBufferIdx+readFrameLength+FTD_RX_SYNC_WORD_SIZE <= availableBytes) {
                    /*! If there are enough bytes to check for another syncword... */

                    /*! Moves to the expected offset of the next syncword... */
                    syncOffset = (syncOffset+(unsigned int)(readFrameLength-FTD_RX_SYNC_WORD_SIZE))&FTD_RX_BUFFER_MASK;
                    availableBufferIdx += readFrameLength;

                    /*! Loads FTD_RX_SYNC_WORD_SIZE bytes in candidateSync... */
                    candidateSync = 0;
                    for (int syncByte = 0; syncByte < FTD_RX_SYNC_WORD_SIZE; syncByte++) {
                        candidateSync = ((candidateSync << 8) & 0xFFFFFF00)+(readDataBuffer[syncOffset] & 0xFF);
                        syncOffset = (syncOffset+1)&FTD_RX_BUFFER_MASK;
                    }

                    /*! And checks the sync word */
                    if (candidateSync == rxSyncWord) {
                        /*! If sync word is found */
                        lastSyncIdx = availableBufferIdx;
                        lastSyncOffset = syncOffset;
                        okFrames++;

                    } else {
                        /*! If sync word is not found... */

                        /*! Tracks back to last found sync word to restore synchronization... */
                        syncOffset = (lastSyncOffset+1)&FTD_RX_BUFFER_MASK;
                        availableBufferIdx = lastSyncIdx+FTD_RX_SYNC_WORD_SIZE;

                        readDataMtxLock.lock(); /*!< Protects data modified in storeDataPackets and bufferDataLossFlag */
                        if (okFrames > 0) { /*!< If at least one correct packet was found process it */
                            this->storeDataFrames(okFrames); /*!< bufferReadOffset is updated by storeDataPackets */
                            okFrames = 0;
                        }

                        bufferDataLossFlag = true;
                        readDataMtxLock.unlock();

                        /*! And switches to the first loop */
                        status = FtdStatusLookingForHeader;
                    }

                } else {
                    /*! If there are not enough bytes to check for another syncword... */

                    /*! Lets the next call to this function know this returned on a sync word found,... */
                    exitOnSyncWord = true;

                    /*! Sends eventually found frames... */
                    if (okFrames > 0) {
                        readDataMtxLock.lock(); /*!< Protects data modified in storeDataPackets */
                        this->storeDataFrames(okFrames); /*!< bufferReadOffset is updated by storeDataPackets */
                        readDataMtxLock.unlock();
                    }

                    /*! And returns */
                    status = FtdStatusBufferFinished;
                }
            }
        }

        /*! Left over bytes that made up a partial frame */
        bytesReadFromDriver = (unsigned int)(availableBytes-availableBufferIdx);
    }
}

void MessageDispatcher::sendCommandsToDevice() {
    FT_STATUS ftRet;
    DWORD bytesToWrite;
    DWORD ftdiWrittenBytes;
    int writeTries = 0;

    /*! Variables used to access the tx raw buffer */
    uint32_t txRawBufferReadIdx = 0; /*!< Index being processed wrt buffer  */

    /*! Variables used to access the tx msg buffer */
    uint32_t txMsgBufferReadOffset = 0; /*!< Offset of the part of buffer to be processed  */

    /*! Variables used to access the tx data buffer */
    uint32_t txDataBufferReadIdx;

    bool notSentTxData;

    unique_lock <mutex> txMutexLock (txMutex);
    txMutexLock.unlock();

    while (!stopConnectionFlag) {
        if (!fwLoadedFlag && !fwLoadedOverrideFlag) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        /***********************\
         *  Data copying part  *
        \***********************/

        txMutexLock.lock();
        while (txMsgBufferReadLength <= 0) {
            txMsgBufferNotEmpty.wait_for(txMutexLock, chrono::milliseconds(100));
            if (stopConnectionFlag) {
                break;
            }
        }
        txMutexLock.unlock();
        if (stopConnectionFlag) {
            continue;
        }

        txRawBufferReadIdx = 0;
        for (txDataBufferReadIdx = 0; txDataBufferReadIdx < txDataBytes; txDataBufferReadIdx++) {
            * ((uint8_t *)(txRawBuffer+txRawBufferReadIdx)) = txMsgBuffer[txMsgBufferReadOffset][txDataBufferReadIdx];
            txRawBufferReadIdx += FTD_TX_WORD_SIZE;
        }

        txMsgBufferReadOffset = (txMsgBufferReadOffset+1)&FTD_TX_MSG_BUFFER_MASK;

        /******************\
         *  Sending part  *
        \******************/

        notSentTxData = true;
        bytesToWrite = (DWORD)txDataBytes;

        while (notSentTxData && (writeTries++ < FTD_MAX_WRITE_TRIES)) { /*! \todo FCON prevedere un modo per notificare ad alto livello e all'utente */
            ftRet = Ftd2xxWrapper::FTW_Write(* ftdiTxHandle, txRawBuffer, bytesToWrite, &ftdiWrittenBytes);

            if (ftRet != FT_OK) {
                continue;
            }

            if (debugLevelEnabled(DebugLevelTx)) {
                fprintf(txFid, "\n%d %d %d\n", txDataBytes, bytesToWrite, ftdiWrittenBytes);
                fflush(txFid);

                for (int i = 0; i < txDataBytes; i++) {
                    fprintf(txFid, "%03d:%02x ", i, txRawBuffer[i]);
                    if (i % 16 == 15) {
                        fprintf(txFid, "\n");
                    }
                }
                fprintf(txFid, "\n");
                fflush(txFid);
            }

            /*! If less bytes than need are sent purge the buffer and retry */
            if (ftdiWrittenBytes < bytesToWrite) {
                /*! Cleans TX buffer */
                Ftd2xxWrapper::FTW_Purge(* ftdiTxHandle, FT_PURGE_TX);

            } else {
                notSentTxData = false;
                writeTries = 0;
            }
        }

        txMutexLock.lock();
        txMsgBufferReadLength--;
        txMsgBufferNotFull.notify_all();
        txMutexLock.unlock();
    }
}

void MessageDispatcher::storeDataFrames(unsigned int framesNum) {
    uint16_t value;
    uint16_t unfilteredValue;
    uint8_t infoIndex;
    uint8_t infoValue;
    bool increaseRangeFlag;
    bool decreaseRangeFlag = true;
    bufferIncreaseCurrentRangeFlag = true;

    for (unsigned int frameIdx = 0; frameIdx < framesNum; frameIdx++) {
        /*! Skips the sync word at the beginning of each packet */
        bufferReadOffset = (bufferReadOffset+(unsigned long)FTD_RX_SYNC_WORD_SIZE)&FTD_RX_BUFFER_MASK;

        /*! Extract info struct */
        infoIndex = *(readDataBuffer+bufferReadOffset);
        bufferReadOffset = (bufferReadOffset+1)&FTD_RX_BUFFER_MASK;

        infoValue = *(readDataBuffer+bufferReadOffset);
        bufferReadOffset = (bufferReadOffset+1)&FTD_RX_BUFFER_MASK;

        if (infoIndex < infoStructSize) {
            infoStructPtr[infoIndex] = infoValue;
        }

        /*! Get current and voltage data */
        for (int packetIdx = 0; packetIdx < packetsPerFrame; packetIdx++) {
            for (unsigned short channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
                value = 0;

                for (unsigned int byteIdx = 0; byteIdx < FTD_RX_WORD_SIZE; byteIdx++) {
                    value <<= 8;
                    value += *(readDataBuffer+bufferReadOffset);
                    bufferReadOffset = (bufferReadOffset+1)&FTD_RX_BUFFER_MASK;
                }

                if (channelIdx < voltageChannelsNum) {
                    /*! Value is an uint, so before dividing cast to int, so that negative numbers are divided correctly */
                    value = (uint16_t)(((int16_t)value)/voltageRangeDivider+voltageReferenceOffset);
                    unfilteredValue = value;
                    increaseRangeFlag = false;

                } else if (channelIdx < voltageChannelsNum+currentChannelsNum) {
                    if ((value > UINT16_CURRENT_RANGE_INCREASE_MINIMUM_THRESHOLD) && (value < UINT16_CURRENT_RANGE_INCREASE_MAXIMUM_THRESHOLD)) {
                        /*! Suggest to increase range if any of the channels is above the threshold */
                        increaseRangeFlag = true;
                        if ((value == UINT16_POSITIVE_SATURATION) || (value == UINT16_NEGATIVE_SATURATION)) {
                            bufferSaturationFlag = true;
                        }

                    } else if ((value < UINT16_CURRENT_RANGE_DECREASE_MINIMUM_THRESHOLD) && (value > UINT16_CURRENT_RANGE_DECREASE_MAXIMUM_THRESHOLD)) {
                        /*! Suggest to decrease range only if all the channels are below the threshold in the whole frame (otherwise noise could bring all values within threshold and trigger spurious changes) */
                        decreaseRangeFlag = false;
                    }

                    this->processCurrentData(channelIdx, value, unfilteredValue);

                } else { // GP values
                    unfilteredValue = value;
                }

                outputDataBuffer[outputBufferWriteOffset][channelIdx] = value;
                outputUnfiteredDataBuffer[outputBufferWriteOffset][channelIdx] = unfilteredValue;
            }

            /*! Check that in each packet at least one channel is above threshold for the whole frame */
            bufferIncreaseCurrentRangeFlag &= increaseRangeFlag;

            if (++ferdIdx >= ferdL) {
                /*! At the moment the front end reset denoiser is only available for devices that apply the same current range on all channels */
                ferdIdx = 0;
            }

            if (iirOff < 1) {
                iirOff = IIR_ORD;

            } else {
                iirOff--;
            }

            outputBufferWriteOffset = (outputBufferWriteOffset+1)&ER4CL_OUTPUT_BUFFER_MASK;
            outputBufferAvailablePackets++;
        }
    }

    if (decreaseRangeFlag) {
        bufferDecreaseCurrentRangeFlag = true;
    }

    /*! If too many packets are written but not read from the user the buffer saturates */
    if (outputBufferAvailablePackets > ER4CL_OUTPUT_BUFFER_SIZE) {
        outputBufferAvailablePackets = ER4CL_OUTPUT_BUFFER_SIZE; /*!< Saturates available packets */
        outputBufferReadOffset = outputBufferWriteOffset; /*! Move read offset just on top of the write offset so that it can read up to 1 position before after a full buffer read */
        outputBufferOverflowFlag = true;
    }
}

void MessageDispatcher::stackOutgoingMessage(vector <uint8_t> &txDataMessage) {
    unique_lock <mutex> txMutexLock (txMutex);
    while (txMsgBufferReadLength >= FTD_TX_MSG_BUFFER_SIZE) {
        txMsgBufferNotFull.wait(txMutexLock);
    }

    txMsgBuffer[txMsgBufferWriteOffset] = txDataMessage;
    txMsgBufferWriteOffset = (txMsgBufferWriteOffset+1)&FTD_TX_MSG_BUFFER_MASK;
    txMsgBufferReadLength++;
    txMsgBufferNotEmpty.notify_all();
}

void MessageDispatcher::int322uint16(int32_t from, vector <uint16_t> &to, size_t offset) {
    to[offset] = from & 0xFFFF;
    to[offset+1] = (from >> 16) & 0xFFFF;
}

void MessageDispatcher::uint322uint16(uint32_t from, vector <uint16_t> &to, size_t offset) {
    to[offset] = from & 0xFFFF;
    to[offset+1] = (from >> 16) & 0xFFFF;
}

void MessageDispatcher::computeMinimumPacketNumber() {
    Measurement_t samplingRateInHz = samplingRate;
    samplingRateInHz.convertValue(UnitPfxNone);
    minStoreFrameNumber = (unsigned long)ceil(FTD_FEW_PACKET_COEFF*samplingRateInHz.value/((double)packetsPerFrame));
    minReadFrameNumber = (unsigned long)min(minStoreFrameNumber, (unsigned long)ceil(((double)FTD_MAX_BYTES_TO_WAIT_FOR)/(double)readFrameLength))/minReadFrameNumberMargin;
    if (minReadFrameNumber == 0) {
        minReadFrameNumber = 1;
    }
    minReadFrameNumberTries = minStoreFrameNumber/minReadFrameNumber+2;
    fewFramesSleep = (unsigned int)ceil(((double)(minReadFrameNumber*(unsigned long)packetsPerFrame))/samplingRateInHz.value*1.0e6);
}

void MessageDispatcher::initializeRawDataFilterVariables() {
    iirX = new double * [totalChannelsNum];
    iirY = new double * [totalChannelsNum];
    for (unsigned int channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
        iirX[channelIdx] = new double[IIR_ORD+1];
        iirY[channelIdx] = new double[IIR_ORD+1];
        for (int tapIdx = 0; tapIdx < IIR_ORD+1; tapIdx++) {
            iirX[channelIdx][tapIdx] = 0.0;
            iirY[channelIdx][tapIdx] = 0.0;
        }
    }
}

void MessageDispatcher::computeFilterCoefficients() {
    if (rawDataFilterActiveFlag && (rawDataFilterCutoffFrequency < samplingRate*0.5)) {
        rawDataFilterCutoffFrequency.convertValue(1.0/integrationStep.multiplier());

        double k1 = tan(M_PI*rawDataFilterCutoffFrequency.value*integrationStep.value);
        double k12 = k1*k1;
        double k2 = -2+2*k12; /*!< frequently used expression */
        double d = 1.0/(1.0+k1*IIR_2_SIN_PI_4+k12); /*!< denominator */

        /*! Denominators */
        iirDen[0] = 1.0;
        iirDen[1] = k2*d;
        iirDen[2] = (-1.0-k2+k12*k12+k12*IIR_2_COS_PI_4_2)*d*d;

        /*! Gains and numerators */
        double iirG;
        if (rawDataFilterLowPassFlag) {
            iirG = (1.0+iirDen[1]+iirDen[2])*0.25;

            iirNum[1] = 2.0*iirG;

        } else {
            iirG = (1.0-iirDen[1]+iirDen[2])*0.25;

            iirNum[1] = -2.0*iirG;
        }

        iirNum[0] = iirG;
        iirNum[2] = iirG;

    } else {
        /*! Delta impulse response with no autoregressive part */
        iirNum[0] = 1.0;
        iirNum[1] = 0.0;
        iirNum[2] = 0.0;
        iirDen[0] = 1.0;
        iirDen[1] = 0.0;
        iirDen[2] = 0.0;
    }

    /*! reset FIFOs */
    for (uint16_t channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
        for (int tapIdx = 0; tapIdx < IIR_ORD+1; tapIdx++) {
            iirX[channelIdx][tapIdx] = 0.0;
            iirY[channelIdx][tapIdx] = 0.0;
        }
    }
}

double MessageDispatcher::applyFilter(uint16_t channelIdx, double x) {
    /*! 2nd order Butterworth filter */
    int tapIdx;

    int coeffIdx = 0;
    iirX[channelIdx][iirOff] = x;
    double y = x*iirNum[coeffIdx++];

    for (tapIdx = iirOff+1; tapIdx <= IIR_ORD; tapIdx++) {
        y += iirX[channelIdx][tapIdx]*iirNum[coeffIdx]-iirY[channelIdx][tapIdx]*iirDen[coeffIdx];
        coeffIdx++;
    }

    for (tapIdx = 0; tapIdx < iirOff; tapIdx++) {
        y += iirX[channelIdx][tapIdx]*iirNum[coeffIdx]-iirY[channelIdx][tapIdx]*iirDen[coeffIdx];
        coeffIdx++;
    }

    iirY[channelIdx][iirOff] = y;
    return y;
}

void MessageDispatcher::manageVoltageReference() {
    if (addVoltageReferenceToReadout) {
        voltageReference.convertValue(voltageRange.prefix);
        voltageReferenceOffset = (int16_t)(voltageReference.value/voltageResolution);
    }
}

MessageDispatcherLegacyEdr3::MessageDispatcherLegacyEdr3(string deviceId) :
    MessageDispatcher(deviceId) {

}

MessageDispatcherLegacyEdr3::~MessageDispatcherLegacyEdr3() {

}

void MessageDispatcherLegacyEdr3::storeDataFrames(unsigned int framesNum) {
    uint16_t value;
    uint16_t unfilteredValue;
    bool increaseRangeFlag;
    bool decreaseRangeFlag = true;
    bufferIncreaseCurrentRangeFlag = true;

    for (unsigned int frameIdx = 0; frameIdx < framesNum; frameIdx++) {
        /*! Skips the sync word at the beginning of each packet */
        bufferReadOffset = (bufferReadOffset+(unsigned long)FTD_RX_SYNC_WORD_SIZE)&FTD_RX_BUFFER_MASK;

        /*! Get current and voltage data */
        for (int packetIdx = 0; packetIdx < packetsPerFrame; packetIdx++) {
            for (unsigned short channelIdx = 0; channelIdx < totalChannelsNum; channelIdx++) {
                value = 0;

                for (unsigned int byteIdx = 0; byteIdx < FTD_RX_WORD_SIZE; byteIdx++) {
                    value <<= 8;
                    value += *(readDataBuffer+bufferReadOffset);
                    bufferReadOffset = (bufferReadOffset+1)&FTD_RX_BUFFER_MASK;
                }

                if (channelIdx < voltageChannelsNum) {
                    value -= rawVoltageZero; /*! Offset binary conversion to 2's complement */
                    value = (uint16_t)(((int16_t)value)/voltageRangeDivider+voltageReferenceOffset);
                    unfilteredValue = value;
                    increaseRangeFlag = false;

                } else {
                    value -= 0x8000; /*! Offset binary conversion to 2's complement */

                    if ((value > UINT16_CURRENT_RANGE_INCREASE_MINIMUM_THRESHOLD) && (value < UINT16_CURRENT_RANGE_INCREASE_MAXIMUM_THRESHOLD)) {
                        /*! Suggest to increase range if any of the channels is above the threshold */
                        increaseRangeFlag = true;
                        if ((value == UINT16_POSITIVE_SATURATION) || (value == UINT16_NEGATIVE_SATURATION)) {
                            bufferSaturationFlag = true;
                        }

                    } else if ((value < UINT16_CURRENT_RANGE_DECREASE_MINIMUM_THRESHOLD) && (value > UINT16_CURRENT_RANGE_DECREASE_MAXIMUM_THRESHOLD)) {
                        /*! Suggest to decrease range only if all the channels are below the threshold in the whole frame (otherwise noise could bring all values within threshold and trigger spurious changes) */
                        decreaseRangeFlag = false;
                    }

                    this->processCurrentData(channelIdx, value, unfilteredValue);
                }

                outputDataBuffer[outputBufferWriteOffset][channelIdx] = value;
                outputUnfiteredDataBuffer[outputBufferWriteOffset][channelIdx] = unfilteredValue;
            }

            /*! Check that in each packet at least one channel is above threshold for the whole frame */
            bufferIncreaseCurrentRangeFlag &= increaseRangeFlag;

            if (++ferdIdx >= ferdL) {
                /*! At the moment the front end reset denoiser is only available for devices that apply the same current range on all channels */
                ferdIdx = 0;
            }

            if (iirOff < 1) {
                iirOff = IIR_ORD;

            } else {
                iirOff--;
            }

            outputBufferWriteOffset = (outputBufferWriteOffset+1)&ER4CL_OUTPUT_BUFFER_MASK;
            outputBufferAvailablePackets++;
        }
    }

    if (decreaseRangeFlag) {
        bufferDecreaseCurrentRangeFlag = true;
    }

    /*! If too many packets are written but not read from the user the buffer saturates */
    if (outputBufferAvailablePackets > ER4CL_OUTPUT_BUFFER_SIZE) {
        outputBufferAvailablePackets = ER4CL_OUTPUT_BUFFER_SIZE; /*!< Saturates available packets */
        outputBufferReadOffset = outputBufferWriteOffset; /*! Move read offset just on top of the write offset so that it can read up to 1 position before after a full buffer read */
        outputBufferOverflowFlag = true;
    }
}
