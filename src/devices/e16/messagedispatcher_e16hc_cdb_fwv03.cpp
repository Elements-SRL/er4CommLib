#include "messagedispatcher_e16hc_cdb_fwv03.h"
#include "messagedispatcher.h"

using namespace std;
#ifndef ER4COMMLIB_LABVIEW_WRAPPER
using namespace er4CommLib;
#endif

MessageDispatcher_e16HC_CDB_PCBV01_FWV03::MessageDispatcher_e16HC_CDB_PCBV01_FWV03(string id) :
    MessageDispatcher(id) {

    /************************\
     * Communication format *
    \************************/

    ftdiEepromId = FtdiEepromId56;
    rxChannel = 'A';
    txChannel = 'A';

    rxSyncWord = 0x7FFF8000;
    txSyncWord = 0x80;

    packetsPerFrame = 16;

    voltageChannelsNum = 1;
    currentChannelsNum = 16;
    gpChannelsNum = GpChannelsNum;
    totalChannelsNum = voltageChannelsNum+currentChannelsNum+gpChannelsNum;

    readFrameLength = FTD_RX_SYNC_WORD_SIZE+FTD_RX_INFO_WORD_SIZE+(packetsPerFrame*(int)totalChannelsNum)*(int)FTD_RX_WORD_SIZE;

    infoStructSize = sizeof(InfoStruct_t);
    infoStructPtr = (uint8_t *)&infoStruct;

    maxOutputPacketsNum = ER4CL_DATA_ARRAY_SIZE/totalChannelsNum;

    txDataBytes = 119;

    /*! Protocols parameters */
    double protocolFpgaClockFrequencyHz = 10.0e6;

    RangedMeasurement_t refSquareTimeRange;
    refSquareTimeRange.step = 1000.0/protocolFpgaClockFrequencyHz;
    refSquareTimeRange.min = refSquareTimeRange.step;
    refSquareTimeRange.max = UINT32_MAX*refSquareTimeRange.step;
    refSquareTimeRange.prefix = UnitPfxMilli;
    refSquareTimeRange.unit = "s";

    refRampTimeRange.step = 1.0/protocolFpgaClockFrequencyHz;
    refRampTimeRange.min = refRampTimeRange.step;
    refRampTimeRange.max = UINT35_MAX*refRampTimeRange.step;
    refRampTimeRange.prefix = UnitPfxNone;
    refRampTimeRange.unit = "s";

    /**********************\
     * Available settings *
    \**********************/

    /*! Current ranges */
    independentCurrentRangesFlag = false;
    currentRangesNum = CurrentRangesNum;
    currentRangesArray.resize(currentRangesNum);
    currentRangesArray[CurrentRange200nA].min = -200.0;
    currentRangesArray[CurrentRange200nA].max = 200.0;
    currentRangesArray[CurrentRange200nA].step = currentRangesArray[CurrentRange200nA].max/SHORT_MAX;
    currentRangesArray[CurrentRange200nA].prefix = UnitPfxNano;
    currentRangesArray[CurrentRange200nA].unit = "A";
    currentRangesArray[CurrentRange4uA].min = -4000.0;
    currentRangesArray[CurrentRange4uA].max = 4000.0;
    currentRangesArray[CurrentRange4uA].step = currentRangesArray[CurrentRange4uA].max/SHORT_MAX;
    currentRangesArray[CurrentRange4uA].prefix = UnitPfxNano;
    currentRangesArray[CurrentRange4uA].unit = "A";
    defaultCurrentRangesIdx.resize(currentChannelsNum);
    for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
        defaultCurrentRangesIdx[channelIdx] = CurrentRange4uA;
    }

    /*! Voltage ranges */
    voltageRangesNum = VoltageRangesNum;
    voltageRangesArray.resize(voltageRangesNum);
    voltageRangesArray[VoltageRange15V].min = -15000.0;
    voltageRangesArray[VoltageRange15V].max = 15000.0;
    voltageRangesArray[VoltageRange15V].step = 0.625;
    voltageRangesArray[VoltageRange15V].prefix = UnitPfxMilli;
    voltageRangesArray[VoltageRange15V].unit = "V";
    defaultVoltageRangeIdx = VoltageRange15V;
    voltageRangeDivider = 8;

    /*! Voltage reference ranges */
    invertedDacExtFlag = true;

    voltageReferenceRangesNum = VoltageReferenceRangesNum;
    voltageReferenceRangesArray.resize(voltageReferenceRangesNum);
    voltageReferenceRangesArray[VoltageReferenceRange2V].min = -1250.0;
    voltageReferenceRangesArray[VoltageReferenceRange2V].max = 1250.0;
    voltageReferenceRangesArray[VoltageReferenceRange2V].step = 0.0625;
    voltageReferenceRangesArray[VoltageReferenceRange2V].prefix = UnitPfxMilli;
    voltageReferenceRangesArray[VoltageReferenceRange2V].unit = "V";
    voltageReferenceRangesArray[VoltageReferenceRange15V].min = -15000.0;
    voltageReferenceRangesArray[VoltageReferenceRange15V].max = 15000.0;
    voltageReferenceRangesArray[VoltageReferenceRange15V].step = 0.625;
    voltageReferenceRangesArray[VoltageReferenceRange15V].prefix = UnitPfxMilli;
    voltageReferenceRangesArray[VoltageReferenceRange15V].unit = "V";
    defaultVoltageReferenceRangeIdx = VoltageReferenceRange15V;

    double vcm_mV = 1650.0;
    double levels = 4095.0;
    double R114 = 11.0e3;
    double R108 = 4.99e3;
    double R114partR108 = R108/(R108+R114);
    double R103 = 162e3;
    double R99 = 26.7e3;
    double VadcVRef = 1250.0;
    double R104 = 110.0e3;
    double R106 = 49.9e3;
    double U25Bpin5 = VadcVRef*R106/(R104+R106);
    double R101 = 162.0e3;
    double R100 = 26.7e3;

    gpRangesNum.resize(gpChannelsNum);
    gpRangesNum[GpChannelVoltageReference] = VoltageReferenceRangesNum;
    gpRangesArray.resize(gpChannelsNum);
    gpRangesArray[GpChannelVoltageReference].resize(VoltageReferenceRangesNum);
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange2V].step = 1000.0/R114partR108/levels;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange2V].min = -vcm_mV;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange2V].max = voltageReferenceRangesArray[VoltageReferenceRange2V].max;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange2V].prefix = UnitPfxMilli;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange2V].unit = "V";
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange15V].step = 1000.0/(R99/R103)/(R100/R101)/levels;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange15V].min = -vcm_mV-U25Bpin5*(1.0+R100/R101)/(R100/R101)/(R99/R103);
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange15V].max = voltageReferenceRangesArray[VoltageReferenceRange15V].max;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange15V].prefix = UnitPfxMilli;
    gpRangesArray[GpChannelVoltageReference][VoltageReferenceRange15V].unit = "V";
    gpNames.resize(gpChannelsNum);
    gpNames[GpChannelVoltageReference] = "Voltage reference";
    defaultGpRangesIdx.resize(gpChannelsNum);
    defaultGpRangesIdx[GpChannelVoltageReference] = VoltageReferenceRange15V;
    selectedGpRangesIdx.resize(gpChannelsNum);
    selectedGpRangesIdx[GpChannelVoltageReference] = defaultGpRangesIdx[GpChannelVoltageReference];
    gpResolutions.resize(gpChannelsNum);
    gpOffsets.resize(gpChannelsNum);

    /*! Sampling rates */
    samplingRatesNum = SamplingRatesNum;
    samplingRatesArray.resize(samplingRatesNum);
    samplingRatesArray[SamplingRate1_25kHz].value = 1.25;
    samplingRatesArray[SamplingRate1_25kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate1_25kHz].unit = "Hz";
    samplingRatesArray[SamplingRate5kHz].value = 5.0;
    samplingRatesArray[SamplingRate5kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate5kHz].unit = "Hz";
    samplingRatesArray[SamplingRate10kHz].value = 10.0;
    samplingRatesArray[SamplingRate10kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate10kHz].unit = "Hz";
    samplingRatesArray[SamplingRate20kHz].value = 20.0;
    samplingRatesArray[SamplingRate20kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate20kHz].unit = "Hz";
    samplingRatesArray[SamplingRate50kHz].value = 50.0;
    samplingRatesArray[SamplingRate50kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate50kHz].unit = "Hz";
    samplingRatesArray[SamplingRate100kHz].value = 100.0;
    samplingRatesArray[SamplingRate100kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate100kHz].unit = "Hz";
    samplingRatesArray[SamplingRate200kHz].value = 200.0;
    samplingRatesArray[SamplingRate200kHz].prefix = UnitPfxKilo;
    samplingRatesArray[SamplingRate200kHz].unit = "Hz";
    defaultSamplingRateIdx = SamplingRate1_25kHz;

    realSamplingRatesArray.resize(samplingRatesNum);
    realSamplingRatesArray[SamplingRate1_25kHz].value = 1.25e3/1024.0;
    realSamplingRatesArray[SamplingRate1_25kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate1_25kHz].unit = "Hz";
    realSamplingRatesArray[SamplingRate5kHz].value = 1.25e3/256.0;
    realSamplingRatesArray[SamplingRate5kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate5kHz].unit = "Hz";
    realSamplingRatesArray[SamplingRate10kHz].value = 1.25e3/128.0;
    realSamplingRatesArray[SamplingRate10kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate10kHz].unit = "Hz";
    realSamplingRatesArray[SamplingRate20kHz].value = 1.25e3/64.0;
    realSamplingRatesArray[SamplingRate20kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate20kHz].unit = "Hz";
    realSamplingRatesArray[SamplingRate50kHz].value = 50.0;
    realSamplingRatesArray[SamplingRate50kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate50kHz].unit = "Hz";
    realSamplingRatesArray[SamplingRate100kHz].value = 100.0;
    realSamplingRatesArray[SamplingRate100kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate100kHz].unit = "Hz";
    realSamplingRatesArray[SamplingRate200kHz].value = 200.0;
    realSamplingRatesArray[SamplingRate200kHz].prefix = UnitPfxKilo;
    realSamplingRatesArray[SamplingRate200kHz].unit = "Hz";

    integrationStepArray.resize(samplingRatesNum);
    integrationStepArray[SamplingRate1_25kHz].value = 1024.0/1.25;
    integrationStepArray[SamplingRate1_25kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate1_25kHz].unit = "s";
    integrationStepArray[SamplingRate5kHz].value = 256.0/1.25;
    integrationStepArray[SamplingRate5kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate5kHz].unit = "s";
    integrationStepArray[SamplingRate10kHz].value = 128.0/1.25;
    integrationStepArray[SamplingRate10kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate10kHz].unit = "s";
    integrationStepArray[SamplingRate20kHz].value = 64.0/1.25;
    integrationStepArray[SamplingRate20kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate20kHz].unit = "s";
    integrationStepArray[SamplingRate50kHz].value = 20.0;
    integrationStepArray[SamplingRate50kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate50kHz].unit = "s";
    integrationStepArray[SamplingRate100kHz].value = 10.0;
    integrationStepArray[SamplingRate100kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate100kHz].unit = "s";
    integrationStepArray[SamplingRate200kHz].value = 5.0;
    integrationStepArray[SamplingRate200kHz].prefix = UnitPfxMicro;
    integrationStepArray[SamplingRate200kHz].unit = "s";

    voltageOffsetCompensationGain.value = 1.0;
    voltageOffsetCompensationGain.prefix = UnitPfxMilli;
    voltageOffsetCompensationGain.unit = "V";

    /*! Oversampling ratios */
    oversamplingImplemented = false;
    oversamplingRatiosNum = OversamplingRatiosNum;
    oversamplingRatiosArray.resize(oversamplingRatiosNum);
    oversamplingRatiosArray[OversamplingRatioX1] = 1;

    /*! Voltage filters */
    dacIntFilterAvailable = false;
    voltageStimulusLpfOptionsNum = VoltageStimulusLpfsNum;
    voltageStimulusLpfOptions.resize(voltageStimulusLpfOptionsNum);

    dacExtFilterAvailable = true;
    voltageReferenceLpfOptionsNum = VoltageReferenceLpfsNum;
    voltageReferenceLpfOptions.resize(voltageReferenceLpfOptionsNum);
    voltageReferenceLpfOptions[VoltageReferenceLpf3Hz].value = 3.0;
    voltageReferenceLpfOptions[VoltageReferenceLpf3Hz].prefix = UnitPfxNone;
    voltageReferenceLpfOptions[VoltageReferenceLpf3Hz].unit = "Hz";
    voltageReferenceLpfOptions[VoltageReferenceLpf180kHz].value = 180.0;
    voltageReferenceLpfOptions[VoltageReferenceLpf180kHz].prefix = UnitPfxKilo;
    voltageReferenceLpfOptions[VoltageReferenceLpf180kHz].unit = "Hz";
    addVoltageReferenceToReadout = false;
    voltageReferenceLpfRange = VoltageRange15V;

    resetCalibrationFlag = true;

    /*! Front end denoiser */
    ferdImplementedFlag = false;
    maxFerdSize = 512;

    /*! Default values */
    selectedVoltageRangeIdx = defaultVoltageRangeIdx;
    selectedCurrentRangesIdx = defaultCurrentRangesIdx;
    selectedSamplingRateIdx = defaultSamplingRateIdx;

    currentRanges.resize(currentChannelsNum);
    currentResolutions.resize(currentChannelsNum);
    for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
        currentRanges[channelIdx] = currentRangesArray[selectedCurrentRangesIdx[channelIdx]];
        currentResolutions[channelIdx] = currentRangesArray[selectedCurrentRangesIdx[channelIdx]].step;
    }
    gpRanges.resize(gpChannelsNum);
    gpResolutions.resize(gpChannelsNum);
    gpOffsets.resize(gpChannelsNum);
    for (uint16_t channelIdx = 0; channelIdx < gpChannelsNum; channelIdx++) {
        gpRanges[channelIdx] = gpRangesArray[channelIdx][selectedGpRangesIdx[channelIdx]];
        gpResolutions[channelIdx] = gpRangesArray[channelIdx][selectedGpRangesIdx[channelIdx]].step;
        gpOffsets[channelIdx] = gpRangesArray[channelIdx][selectedGpRangesIdx[channelIdx]].min;
    }
    voltageRange = voltageRangesArray[selectedVoltageRangeIdx];
    voltageResolution = voltageRangesArray[selectedVoltageRangeIdx].step*(double)voltageRangeDivider;
    voltageReferenceRange = voltageReferenceRangesArray[selectedVoltageReferenceRangeIdx];
    baseSamplingRate = realSamplingRatesArray[selectedSamplingRateIdx];
    samplingRate = baseSamplingRate;
    integrationStep = integrationStepArray[selectedSamplingRateIdx];

    /*************\
     * Protocols *
    \*************/

    /*! Voltage ranges */
    protocolVoltageRangesArray.resize(ProtocolVoltageRangesNum);
    protocolVoltageRangesArray[ProtocolVoltageRange500mV].min = -511.0;
    protocolVoltageRangesArray[ProtocolVoltageRange500mV].max = 512.0;
    protocolVoltageRangesArray[ProtocolVoltageRange500mV].step = 0.0625;
    protocolVoltageRangesArray[ProtocolVoltageRange500mV].prefix = UnitPfxMilli;
    protocolVoltageRangesArray[ProtocolVoltageRange500mV].unit = "V";

    /*! Time ranges */
    protocolTimeRangesArray.resize(ProtocolTimeRangesNum);
    protocolTimeRangesArray[ProtocolTimeRange2_10ms].min = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange2_10ms].max = 1000.0;
    protocolTimeRangesArray[ProtocolTimeRange2_10ms].step = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange2_10ms].prefix = UnitPfxMilli;
    protocolTimeRangesArray[ProtocolTimeRange2_10ms].unit = "s";
    protocolTimeRangesArray[ProtocolTimeRange0to2_28].min = 0.0;
    protocolTimeRangesArray[ProtocolTimeRange0to2_28].max = 200.0e6;
    protocolTimeRangesArray[ProtocolTimeRange0to2_28].step = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange0to2_28].prefix = UnitPfxMilli;
    protocolTimeRangesArray[ProtocolTimeRange0to2_28].unit = "s";
    protocolTimeRangesArray[ProtocolTimeRange1to2_28].min = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange1to2_28].max = 200.0e6;
    protocolTimeRangesArray[ProtocolTimeRange1to2_28].step = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange1to2_28].prefix = UnitPfxMilli;
    protocolTimeRangesArray[ProtocolTimeRange1to2_28].unit = "s";
    protocolTimeRangesArray[ProtocolTimeRange1orMore].min = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange1orMore].max = (numeric_limits <double> ::max)();
    protocolTimeRangesArray[ProtocolTimeRange1orMore].step = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange1orMore].prefix = UnitPfxMilli;
    protocolTimeRangesArray[ProtocolTimeRange1orMore].unit = "s";
    protocolTimeRangesArray[ProtocolTimeRangeSigned2_27].min = -100.0e6;
    protocolTimeRangesArray[ProtocolTimeRangeSigned2_27].max = 100.0e6;
    protocolTimeRangesArray[ProtocolTimeRangeSigned2_27].step = 1.0;
    protocolTimeRangesArray[ProtocolTimeRangeSigned2_27].prefix = UnitPfxMilli;
    protocolTimeRangesArray[ProtocolTimeRangeSigned2_27].unit = "s";
    protocolTimeRangesArray[ProtocolTimeRange1to2_25].min = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange1to2_25].max = 30.0e6;
    protocolTimeRangesArray[ProtocolTimeRange1to2_25].step = 1.0;
    protocolTimeRangesArray[ProtocolTimeRange1to2_25].prefix = UnitPfxMilli;
    protocolTimeRangesArray[ProtocolTimeRange1to2_25].unit = "s";

    /*! Protocol selection */
    protocolsNames.resize(ProtocolsNum);
    protocolsNames[ProtocolConstant] = "Constant";
    protocolsNames[ProtocolTriangular] = "Triangular";
    protocolsNames[ProtocolSquareWave] = "Square wave";
    protocolsNames[ProtocolConductance] = "Conductance";
    protocolsNames[ProtocolVariableAmplitude] = "Variable Amplitude";
    protocolsNames[ProtocolVariableDuration] = "Variable Duration";
    protocolsNames[ProtocolRamp] = "Ramp";
    protocolsNames[ProtocolCyclicVoltammetry] = "Cyclic Voltammetry";
    defaultProtocol = ProtocolConstant;
    selectedProtocol = defaultProtocol;
    triangularProtocolIdx = ProtocolTriangular;
    sealTestProtocolIdx = ProtocolSquareWave;

    protocolsImages.resize(ProtocolsNum);
    protocolsImages[ProtocolConstant] = "holdingVoltage001";
    protocolsImages[ProtocolTriangular] = "triangularParametric001";
    protocolsImages[ProtocolSquareWave] = "sealTest001";
    protocolsImages[ProtocolConductance] = "conductance001";
    protocolsImages[ProtocolVariableAmplitude] = "stepVariableAmplitude001";
    protocolsImages[ProtocolVariableDuration] = "stepVariableDuration001";
    protocolsImages[ProtocolRamp] = "ramp002";
    protocolsImages[ProtocolCyclicVoltammetry] = "cyclicVoltammetry002";

    protocolsAvailableVoltages.resize(ProtocolsNum);
    protocolsAvailableTimes.resize(ProtocolsNum);
    protocolsAvailableSlopes.resize(ProtocolsNum);
    protocolsAvailableFrequencies.resize(ProtocolsNum);
    protocolsAvailableAdimensionals.resize(ProtocolsNum);

    protocolsAvailableVoltages[ProtocolConstant].push_back(ProtocolVHold);

    protocolsAvailableVoltages[ProtocolTriangular].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolTriangular].push_back(ProtocolVPk);
    protocolsAvailableTimes[ProtocolTriangular].push_back(ProtocolTPe);

    protocolsAvailableVoltages[ProtocolSquareWave].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolSquareWave].push_back(ProtocolVPulse);
    protocolsAvailableTimes[ProtocolSquareWave].push_back(ProtocolTHold);
    protocolsAvailableTimes[ProtocolSquareWave].push_back(ProtocolTPulse);

    protocolsAvailableVoltages[ProtocolConductance].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolConductance].push_back(ProtocolVPulse);
    protocolsAvailableVoltages[ProtocolConductance].push_back(ProtocolVStep);
    protocolsAvailableTimes[ProtocolConductance].push_back(ProtocolTHold);
    protocolsAvailableTimes[ProtocolConductance].push_back(ProtocolTPulse);
    protocolsAvailableAdimensionals[ProtocolConductance].push_back(ProtocolN);
    protocolsAvailableAdimensionals[ProtocolConductance].push_back(ProtocolNR);

    protocolsAvailableVoltages[ProtocolVariableAmplitude].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolVariableAmplitude].push_back(ProtocolVPulse);
    protocolsAvailableVoltages[ProtocolVariableAmplitude].push_back(ProtocolVStep);
    protocolsAvailableTimes[ProtocolVariableAmplitude].push_back(ProtocolTHold);
    protocolsAvailableTimes[ProtocolVariableAmplitude].push_back(ProtocolTPulse);
    protocolsAvailableAdimensionals[ProtocolVariableAmplitude].push_back(ProtocolN);
    protocolsAvailableAdimensionals[ProtocolVariableAmplitude].push_back(ProtocolNR);

    protocolsAvailableVoltages[ProtocolVariableDuration].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolVariableDuration].push_back(ProtocolVPulse);
    protocolsAvailableTimes[ProtocolVariableDuration].push_back(ProtocolTHold);
    protocolsAvailableTimes[ProtocolVariableDuration].push_back(ProtocolTPulse);
    protocolsAvailableTimes[ProtocolVariableDuration].push_back(ProtocolTStep);
    protocolsAvailableAdimensionals[ProtocolVariableDuration].push_back(ProtocolN);
    protocolsAvailableAdimensionals[ProtocolVariableDuration].push_back(ProtocolNR);

    protocolsAvailableVoltages[ProtocolRamp].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolRamp].push_back(ProtocolVFinal);
    protocolsAvailableVoltages[ProtocolRamp].push_back(ProtocolVInit);
    protocolsAvailableTimes[ProtocolRamp].push_back(ProtocolTHold);
    protocolsAvailableTimes[ProtocolRamp].push_back(ProtocolTPulse);
    protocolsAvailableTimes[ProtocolRamp].push_back(ProtocolTRamp);
    protocolsAvailableAdimensionals[ProtocolRamp].push_back(ProtocolNR);

    protocolsAvailableVoltages[ProtocolCyclicVoltammetry].push_back(ProtocolVHold);
    protocolsAvailableVoltages[ProtocolCyclicVoltammetry].push_back(ProtocolVFinal);
    protocolsAvailableVoltages[ProtocolCyclicVoltammetry].push_back(ProtocolVInit);
    protocolsAvailableTimes[ProtocolCyclicVoltammetry].push_back(ProtocolTHold);
    protocolsAvailableTimes[ProtocolCyclicVoltammetry].push_back(ProtocolTRamp);
    protocolsAvailableAdimensionals[ProtocolCyclicVoltammetry].push_back(ProtocolN);
    protocolsAvailableAdimensionals[ProtocolCyclicVoltammetry].push_back(ProtocolNR);

    /*! Protocol voltages */
    protocolVoltagesNum = ProtocolVoltagesNum;
    protocolVoltageNames.resize(ProtocolVoltagesNum);
    protocolVoltageNames[ProtocolVHold] = "Vhold";
    protocolVoltageNames[ProtocolVPulse] = "Vpulse";
    protocolVoltageNames[ProtocolVStep] = "Vstep";
    protocolVoltageNames[ProtocolVPk] = "Vamp";
    protocolVoltageNames[ProtocolVFinal] = "Vfinal";
    protocolVoltageNames[ProtocolVInit] = "Vinit";

    protocolVoltageRanges.resize(ProtocolVoltagesNum);
    protocolVoltageRanges[ProtocolVHold].step = 1.0;
    protocolVoltageRanges[ProtocolVHold].min = -500.0;
    protocolVoltageRanges[ProtocolVHold].max = 500.0;
    protocolVoltageRanges[ProtocolVHold].prefix = UnitPfxMilli;
    protocolVoltageRanges[ProtocolVHold].unit = "V";
    protocolVoltageRanges[ProtocolVPulse].step = 1.0;
    protocolVoltageRanges[ProtocolVPulse].min = -500.0;
    protocolVoltageRanges[ProtocolVPulse].max = 500.0;
    protocolVoltageRanges[ProtocolVPulse].prefix = UnitPfxMilli;
    protocolVoltageRanges[ProtocolVPulse].unit = "V";
    protocolVoltageRanges[ProtocolVStep].step = 1.0;
    protocolVoltageRanges[ProtocolVStep].min = -500.0;
    protocolVoltageRanges[ProtocolVStep].max = 500.0;
    protocolVoltageRanges[ProtocolVStep].prefix = UnitPfxMilli;
    protocolVoltageRanges[ProtocolVStep].unit = "V";
    protocolVoltageRanges[ProtocolVPk].step = 25.0;
    protocolVoltageRanges[ProtocolVPk].min = 25.0;
    protocolVoltageRanges[ProtocolVPk].max = 4.0*protocolVoltageRanges[ProtocolVPk].step;
    protocolVoltageRanges[ProtocolVPk].prefix = UnitPfxMilli;
    protocolVoltageRanges[ProtocolVPk].unit = "V";
    protocolVoltageRanges[ProtocolVFinal].step = 1.0;
    protocolVoltageRanges[ProtocolVFinal].min = -500.0;
    protocolVoltageRanges[ProtocolVFinal].max = 500.0;
    protocolVoltageRanges[ProtocolVFinal].prefix = UnitPfxMilli;
    protocolVoltageRanges[ProtocolVFinal].unit = "V";
    protocolVoltageRanges[ProtocolVInit].step = 1.0;
    protocolVoltageRanges[ProtocolVInit].min = -500.0;
    protocolVoltageRanges[ProtocolVInit].max = 500.0;
    protocolVoltageRanges[ProtocolVInit].prefix = UnitPfxMilli;
    protocolVoltageRanges[ProtocolVInit].unit = "V";

    protocolVoltageDefault.resize(ProtocolVoltagesNum);
    protocolVoltageDefault[ProtocolVHold].value = 0.0;
    protocolVoltageDefault[ProtocolVHold].prefix = UnitPfxMilli;
    protocolVoltageDefault[ProtocolVHold].unit = "V";
    protocolVoltageDefault[ProtocolVPulse].value = 100.0;
    protocolVoltageDefault[ProtocolVPulse].prefix = UnitPfxMilli;
    protocolVoltageDefault[ProtocolVPulse].unit = "V";
    protocolVoltageDefault[ProtocolVStep].value = 20.0;
    protocolVoltageDefault[ProtocolVStep].prefix = UnitPfxMilli;
    protocolVoltageDefault[ProtocolVStep].unit = "V";
    protocolVoltageDefault[ProtocolVPk].value = 100.0;
    protocolVoltageDefault[ProtocolVPk].prefix = UnitPfxMilli;
    protocolVoltageDefault[ProtocolVPk].unit = "V";
    protocolVoltageDefault[ProtocolVFinal].value = 100.0;
    protocolVoltageDefault[ProtocolVFinal].prefix = UnitPfxMilli;
    protocolVoltageDefault[ProtocolVFinal].unit = "V";
    protocolVoltageDefault[ProtocolVInit].value = -100.0;
    protocolVoltageDefault[ProtocolVInit].prefix = UnitPfxMilli;
    protocolVoltageDefault[ProtocolVInit].unit = "V";
    selectedProtocolVoltage.resize(ProtocolVoltagesNum);
    for (unsigned int idx = 0; idx < ProtocolVoltagesNum; idx++) {
        selectedProtocolVoltage[idx] = protocolVoltageDefault[idx];
    }

    /*! Protocol times */
    protocolTimesNum = ProtocolTimesNum;
    protocolTimeNames.resize(ProtocolTimesNum);
    protocolTimeNames[ProtocolTHold] = "Thold";
    protocolTimeNames[ProtocolTPulse] = "Tpulse";
    protocolTimeNames[ProtocolTStep] = "Tstep";
    protocolTimeNames[ProtocolTRamp] = "Tramp";
    protocolTimeNames[ProtocolTPe] = "TPeriod";

    protocolTimeRanges.resize(ProtocolTimesNum);
    protocolTimeRanges[ProtocolTHold].step = 1.0;
    protocolTimeRanges[ProtocolTHold].min = 0.0;
    protocolTimeRanges[ProtocolTHold].max = UINT28_MAX*protocolTimeRanges[ProtocolTHold].step;
    protocolTimeRanges[ProtocolTHold].prefix = UnitPfxMilli;
    protocolTimeRanges[ProtocolTHold].unit = "s";
    protocolTimeRanges[ProtocolTPulse].step = 1.0;
    protocolTimeRanges[ProtocolTPulse].min = 0.0;
    protocolTimeRanges[ProtocolTPulse].max = UINT28_MAX*protocolTimeRanges[ProtocolTPulse].step;
    protocolTimeRanges[ProtocolTPulse].prefix = UnitPfxMilli;
    protocolTimeRanges[ProtocolTPulse].unit = "s";
    protocolTimeRanges[ProtocolTStep].step = 1.0;
    protocolTimeRanges[ProtocolTStep].min = INT28_MIN*protocolTimeRanges[ProtocolTStep].step;
    protocolTimeRanges[ProtocolTStep].max = INT28_MAX*protocolTimeRanges[ProtocolTStep].step;
    protocolTimeRanges[ProtocolTStep].prefix = UnitPfxMilli;
    protocolTimeRanges[ProtocolTStep].unit = "s";
    protocolTimeRanges[ProtocolTRamp].step = 1.0;
    protocolTimeRanges[ProtocolTRamp].min = 0.0;
    protocolTimeRanges[ProtocolTRamp].max = UINT28_MAX*protocolTimeRanges[ProtocolTRamp].step;
    protocolTimeRanges[ProtocolTRamp].prefix = UnitPfxMilli;
    protocolTimeRanges[ProtocolTRamp].unit = "s";
    protocolTimeRanges[ProtocolTPe].step = 1.0;
    protocolTimeRanges[ProtocolTPe].min = 0.0;
    protocolTimeRanges[ProtocolTPe].max = UINT10_MAX*protocolTimeRanges[ProtocolTPe].step;
    protocolTimeRanges[ProtocolTPe].prefix = UnitPfxMilli;
    protocolTimeRanges[ProtocolTPe].unit = "s";

    protocolTimeDefault.resize(ProtocolTimesNum);
    protocolTimeDefault[ProtocolTHold].value = 100.0;
    protocolTimeDefault[ProtocolTHold].prefix = UnitPfxMilli;
    protocolTimeDefault[ProtocolTHold].unit = "s";
    protocolTimeDefault[ProtocolTPulse].value = 100.0;
    protocolTimeDefault[ProtocolTPulse].prefix = UnitPfxMilli;
    protocolTimeDefault[ProtocolTPulse].unit = "s";
    protocolTimeDefault[ProtocolTStep].value = 20.0;
    protocolTimeDefault[ProtocolTStep].prefix = UnitPfxMilli;
    protocolTimeDefault[ProtocolTStep].unit = "s";
    protocolTimeDefault[ProtocolTRamp].value = 1000.0;
    protocolTimeDefault[ProtocolTRamp].prefix = UnitPfxMilli;
    protocolTimeDefault[ProtocolTRamp].unit = "s";
    protocolTimeDefault[ProtocolTPe].value = 100.0;
    protocolTimeDefault[ProtocolTPe].prefix = UnitPfxMilli;
    protocolTimeDefault[ProtocolTPe].unit = "s";
    selectedProtocolTime.resize(ProtocolTimesNum);
    for (unsigned int idx = 0; idx < ProtocolTimesNum; idx++) {
        selectedProtocolTime[idx] = protocolTimeDefault[idx];
    }

    /*! Protocol adimensionals */
    protocolAdimensionalsNum = ProtocolAdimensionalsNum;
    protocolAdimensionalNames.resize(ProtocolAdimensionalsNum);
    protocolAdimensionalNames[ProtocolN] = "N";
    protocolAdimensionalNames[ProtocolNR] = "NR";

    protocolAdimensionalRanges.resize(ProtocolAdimensionalsNum);
    protocolAdimensionalRanges[ProtocolN].step = 1.0;
    protocolAdimensionalRanges[ProtocolN].min = 0.0;
    protocolAdimensionalRanges[ProtocolN].max = UINT10_MAX*protocolAdimensionalRanges[ProtocolN].step;
    protocolAdimensionalRanges[ProtocolN].prefix = UnitPfxNone;
    protocolAdimensionalRanges[ProtocolN].unit = "";
    protocolAdimensionalRanges[ProtocolNR].step = 1.0;
    protocolAdimensionalRanges[ProtocolNR].min = 0.0;
    protocolAdimensionalRanges[ProtocolNR].max = UINT10_MAX*protocolAdimensionalRanges[ProtocolNR].step;
    protocolAdimensionalRanges[ProtocolNR].prefix = UnitPfxNone;
    protocolAdimensionalRanges[ProtocolNR].unit = "";

    protocolAdimensionalDefault.resize(ProtocolAdimensionalsNum);
    protocolAdimensionalDefault[ProtocolN].value = 5.0;
    protocolAdimensionalDefault[ProtocolN].prefix = UnitPfxNone;
    protocolAdimensionalDefault[ProtocolN].unit = "";
    protocolAdimensionalDefault[ProtocolNR].value = 0.0;
    protocolAdimensionalDefault[ProtocolNR].prefix = UnitPfxNone;
    protocolAdimensionalDefault[ProtocolNR].unit = "";
    selectedProtocolAdimensional.resize(ProtocolAdimensionalsNum);
    for (unsigned int idx = 0; idx < ProtocolAdimensionalsNum; idx++) {
        selectedProtocolAdimensional[idx] = protocolAdimensionalDefault[idx];
    }

    voltageOffsetControlImplemented = true;
    selectedVoltageOffset.resize(currentChannelsNum);
    voltageOffsetRange.step = 1.0;
    voltageOffsetRange.min = -500.0;
    voltageOffsetRange.max = 500.0;
    voltageOffsetRange.prefix = UnitPfxMilli;
    voltageOffsetRange.unit = "V";
    for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
        selectedVoltageOffset[channelIdx].value = 0.0;
        selectedVoltageOffset[channelIdx].prefix = voltageOffsetRange.prefix;
        selectedVoltageOffset[channelIdx].unit = voltageOffsetRange.unit;
    }

    insertionPulseImplemented = true;
    insertionPulseVoltageRange.step = 1.0;
    insertionPulseVoltageRange.min = -500.0;
    insertionPulseVoltageRange.max = 500.0;
    insertionPulseVoltageRange.prefix = UnitPfxMilli;
    insertionPulseVoltageRange.unit = "V";
    insertionPulseDurationRange.step = 1.0;
    insertionPulseDurationRange.min = 1.0;
    insertionPulseDurationRange.max = 15000.0;
    insertionPulseDurationRange.prefix = UnitPfxMilli;
    insertionPulseDurationRange.unit = "s";

    /*! LEDs */
    ledsNum = LedsNum;
    ledsColorsArray.resize(ledsNum);
    ledsColorsArray[LedGreen] = 0x00FF00;

    /**************\
     * EDH format *
    \**************/

    edhFormat =
        "EDH Version: 2.0\n"
        "\n"
        "Elements e16 HC\n"
        "Channels: 17\n"
        "\n"
        "Data header file\n"
        "\n"
        "Amplifier Setup\n"
        "Range: %currentRange%\n" // 200 pA
        "Sampling frequency (SR): %samplingRate%\n" // 1.25 kHz
        "Final Bandwidth: SR/2 (no filter)\n"
        "\n"
        "Acquisition start time: %dateHour%\n" // 04/11/2020 11:28:55.130
        "\n"
        "Active channels: %activeChannels%\n"; // 2 3 4

    /****************************\
     * Device specific controls *
    \****************************/

    customTriggersNum = CustomTriggersNum;
    customTriggersNames.resize(customTriggersNum);
    customTriggersNames[CustomTriggerDacExtProtocolStart] = "Start Stimulus";

    customOptionsNum = CustomOptionsNum;
    customOptionsNames.resize(customOptionsNum);
    customOptionsNames[CustomOptionDacExtProtocol] = "Stimulus Selection";
    customOptionsDescriptions.resize(customOptionsNum);
    customOptionsDescriptions[CustomOptionDacExtProtocol].resize(4);
    customOptionsDescriptions[CustomOptionDacExtProtocol][0] = "Constant";
    customOptionsDescriptions[CustomOptionDacExtProtocol][1] = "Square wave";
    customOptionsDescriptions[CustomOptionDacExtProtocol][2] = "Ramp and back";
    customOptionsDescriptions[CustomOptionDacExtProtocol][3] = "Ramp and conditioning";
    customOptionsDefault.resize(customOptionsNum);
    customOptionsDefault[CustomOptionDacExtProtocol] = 0;

    /* DAC ext */
    double maxDacExtVoltage = 4096.0;
    double voltageAmplifierGain = voltageReferenceRangesArray[VoltageReferenceRange15V].step/voltageReferenceRangesArray[VoltageReferenceRange2V].step;

    voltageReferenceRangesArrayOB.resize(voltageReferenceRangesNum);
    unsigned int voltageReferenceIdx = VoltageReferenceRange2V;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].step = voltageReferenceRangesArray[voltageReferenceIdx].step;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].min = -vcm_mV+voltageReferenceRangesArrayOB[voltageReferenceIdx].step;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].max = maxDacExtVoltage-vcm_mV;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].prefix = UnitPfxMilli;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].unit = "V";

    voltageReferenceIdx = VoltageReferenceRange15V;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].step = voltageReferenceRangesArray[voltageReferenceIdx].step;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].min = -vcm_mV*voltageAmplifierGain+voltageReferenceRangesArrayOB[voltageReferenceIdx].step;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].max = (maxDacExtVoltage-vcm_mV)*voltageAmplifierGain;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].prefix = UnitPfxMilli;
    voltageReferenceRangesArrayOB[voltageReferenceIdx].unit = "V";

    customDoublesNum = CustomDoublesNum;
    customDoublesNames.resize(customDoublesNum);
    customDoublesNames[CustomDoubleDacExtConstV] = "Const Voltage";
    customDoublesNames[CustomDoubleDacExtSquareVHigh] = "Square high voltage";
    customDoublesNames[CustomDoubleDacExtSquareVLow] = "Square low voltage";
    customDoublesNames[CustomDoubleDacExtSquareT] = "Square duration";
    customDoublesNames[CustomDoubleDacExtSquareN] = "Square pulses";
    customDoublesNames[CustomDoubleDacExtRampVInit] = "Ramp start voltage";
    customDoublesNames[CustomDoubleDacExtRampVFinal] = "Ramp end voltage";
    customDoublesNames[CustomDoubleDacExtRampT] = "Ramp duration";
    customDoublesNames[CustomDoubleDacExtRampVThreshold] = "Minimum fabrication voltage";
    customDoublesNames[CustomDoubleDacExtRampIThreshold] = "Fabrication current jump";
    customDoublesRanges.resize(customDoublesNum);
    customDoublesRanges[CustomDoubleDacExtConstV] = voltageReferenceRangesArrayOB[VoltageReferenceRange15V];
    customDoublesRanges[CustomDoubleDacExtSquareVHigh] = voltageReferenceRangesArrayOB[VoltageReferenceRange15V];
    customDoublesRanges[CustomDoubleDacExtSquareVLow] = voltageReferenceRangesArrayOB[VoltageReferenceRange15V];
    customDoublesRanges[CustomDoubleDacExtSquareT] = refSquareTimeRange;
    customDoublesRanges[CustomDoubleDacExtSquareN].min = 0;
    customDoublesRanges[CustomDoubleDacExtSquareN].max = 127;
    customDoublesRanges[CustomDoubleDacExtSquareN].step = 1;
    customDoublesRanges[CustomDoubleDacExtSquareN].prefix = UnitPfxNone;
    customDoublesRanges[CustomDoubleDacExtSquareN].unit = " ";
    customDoublesRanges[CustomDoubleDacExtRampVInit] = voltageReferenceRangesArrayOB[VoltageReferenceRange15V];
    customDoublesRanges[CustomDoubleDacExtRampVFinal] = voltageReferenceRangesArrayOB[VoltageReferenceRange15V];
    customDoublesRanges[CustomDoubleDacExtRampT] = refRampTimeRange;
    customDoublesRanges[CustomDoubleDacExtRampVThreshold] = voltageReferenceRangesArrayOB[VoltageReferenceRange15V];
    customDoublesRanges[CustomDoubleDacExtRampIThreshold] = currentRangesArray[CurrentRange4uA];
    customDoublesDefault.resize(customDoublesNum);
    customDoublesDefault[CustomDoubleDacExtConstV] = 0.0;
    customDoublesDefault[CustomDoubleDacExtSquareVHigh] = 100.0;
    customDoublesDefault[CustomDoubleDacExtSquareVLow] = -100.0;
    customDoublesDefault[CustomDoubleDacExtSquareT] = 4000.0;
    customDoublesDefault[CustomDoubleDacExtSquareN] = 10;
    customDoublesDefault[CustomDoubleDacExtRampVInit] = 0.0;
    customDoublesDefault[CustomDoubleDacExtRampVFinal] = 15000.0;
    customDoublesDefault[CustomDoubleDacExtRampT] = 240.0;
    customDoublesDefault[CustomDoubleDacExtRampVThreshold] = 7000.0;
    customDoublesDefault[CustomDoubleDacExtRampIThreshold] = 10.0;

    /**********\
     * Coders *
    \**********/

    /*! Input controls */
    BoolCoder::CoderConfig_t boolConfig;
    DoubleCoder::CoderConfig_t doubleConfig;

    /*! Device reset */
    boolConfig.initialByte = 1;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 1;
    deviceResetCoder = new BoolArrayCoder(boolConfig);

    /*! Calibration reset */
    boolConfig.initialByte = 2;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 1;
    calibResetCoder = new BoolArrayCoder(boolConfig);

    /*! Select stimulus channel */
    selectStimulusChannelFlag = false;
    singleChannelSSCFlag = false;

    selectStimulusChannelStates.resize(currentChannelsNum);
    for (unsigned int currentIdx = 0; currentIdx < currentChannelsNum; currentIdx++) {
        selectStimulusChannelStates[currentIdx] = false;
    }

    /*! Digital offset compensations */
    digitalOffsetCompensationFlag = true;
    singleChannelDOCFlag = true;
    selectableDOCAutostopFlag = true;

    boolConfig.initialByte = 6;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 16;
    digitalOffsetCompensationCoder = new BoolArrayCoder(boolConfig);

    digitalOffsetCompensationStates.resize(currentChannelsNum);
    for (unsigned int currentIdx = 0; currentIdx < currentChannelsNum; currentIdx++) {
        digitalOffsetCompensationStates[currentIdx] = false;
    }

    boolConfig.initialByte = 8;
    boolConfig.initialBit = 3;
    boolConfig.bitsNum = 1;
    digitalOffsetCompensationResetCoder = new BoolArrayCoder(boolConfig);

    boolConfig.initialByte = 8;
    boolConfig.initialBit = 2;
    boolConfig.bitsNum = 1;
    digitalOffsetCompensationAutostopCoder = new BoolArrayCoder(boolConfig);


    /*! Zap */
    zappableDeviceFlag = false;
    singleChannelZapFlag = false;

    zapStates.resize(currentChannelsNum);
    for (unsigned int currentIdx = 0; currentIdx < currentChannelsNum; currentIdx++) {
        zapStates[currentIdx] = false;
    }

    /*! Channel off */
    channelOnFlag = true;
    singleChannelOnFlag = true;

    boolConfig.initialByte = 10;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 16;
    channelOnCoder = new BoolArrayCoder(boolConfig);

    channelOnStates.resize(currentChannelsNum);
    for (unsigned int currentIdx = 0; currentIdx < currentChannelsNum; currentIdx++) {
        channelOnStates[currentIdx] = false;
    }

    /*! Current range */
    boolConfig.initialByte = 1;
    boolConfig.initialBit = 1;
    boolConfig.bitsNum = 1;
    currentRangeCoders.resize(1);
    currentRangeCoders[0] = new BoolRandomArrayCoder(boolConfig);
    static_cast <BoolRandomArrayCoder *> (currentRangeCoders[0])->addMapItem(1); /*!< 200nA    -> 0b1*/
    static_cast <BoolRandomArrayCoder *> (currentRangeCoders[0])->addMapItem(0); /*!< 4uA      -> 0b0*/

    /*! Voltage range */
    boolConfig.initialByte = 0;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 1;
    voltageRangeCoder = new BoolArrayCoder(boolConfig);

    /*! Voltage reference range */
    boolConfig.initialByte = 2;
    boolConfig.initialBit = 2;
    boolConfig.bitsNum = 3;
    voltageReferenceRangeCoder = new BoolRandomArrayCoder(boolConfig);
    static_cast <BoolRandomArrayCoder *> (voltageReferenceRangeCoder)->addMapItem(1); /*!< Disable DCDC and connect to DAC                  -> 0b001 */
    static_cast <BoolRandomArrayCoder *> (voltageReferenceRangeCoder)->addMapItem(6); /*!< Enable DCDC and connect to the voltage amplifier -> 0b110 */

    /*! Gp range */
    boolConfig.initialByte = 2;
    boolConfig.initialBit = 4;
    boolConfig.bitsNum = 1;
    gpRangeCoders.resize(1);
    gpRangeCoders[0] = new BoolRandomArrayCoder(boolConfig);
    static_cast <BoolRandomArrayCoder *> (gpRangeCoders[0])->addMapItem(0); /*!< 2V    -> 0b0*/
    static_cast <BoolRandomArrayCoder *> (gpRangeCoders[0])->addMapItem(1); /*!< 15V   -> 0b1*/

    /*! Sampling rate */
    boolConfig.initialByte = 1;
    boolConfig.initialBit = 2;
    boolConfig.bitsNum = 5;
    samplingRateCoder = new BoolRandomArrayCoder(boolConfig);
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(16); /*!< 1.25kHz  -> 0b10000 */
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(17); /*!< 5kHz     -> 0b10001 */
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(18); /*!< 10kHz    -> 0b10010 */
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(19); /*!< 20kHz    -> 0b10011 */
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(8);  /*!< 50kHz    -> 0b01000 */
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(9);  /*!< 100kHz   -> 0b01001 */
    static_cast <BoolRandomArrayCoder *> (samplingRateCoder)->addMapItem(10); /*!< 200kHz   -> 0b01010 */

    /*! Protocol selection */
    boolConfig.initialByte = 9;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 4;
    protocolsSelectCoder = new BoolArrayCoder(boolConfig);

    /*! Protocol start */
    boolConfig.initialByte = 9;
    boolConfig.initialBit = 4;
    boolConfig.bitsNum = 1;
    protocolStartCoder = new BoolArrayCoder(boolConfig);

    /*! Protocol voltages */
    protocolVoltageCoders.resize(ProtocolVoltagesNum);
    doubleConfig.initialByte = 16;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVHold].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVHold].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVHold].max;
    protocolVoltageCoders[ProtocolVHold] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 50;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVPulse].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVPulse].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVPulse].max;
    protocolVoltageCoders[ProtocolVPulse] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 54;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVStep].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVStep].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVStep].max;
    protocolVoltageCoders[ProtocolVStep] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 74;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 2;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVPk].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVPk].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVPk].max;
    protocolVoltageCoders[ProtocolVPk] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 80;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVFinal].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVFinal].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVFinal].max;
    protocolVoltageCoders[ProtocolVFinal] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 83;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVInit].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVInit].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVInit].max;
    protocolVoltageCoders[ProtocolVInit] = new DoubleSignAbsCoder(doubleConfig);

    /*! Protocol times */
    protocolTimeCoders.resize(ProtocolTimesNum);
    doubleConfig.initialByte = 56;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 28;
    doubleConfig.resolution = protocolTimeRanges[ProtocolTHold].step;
    doubleConfig.minValue = protocolTimeRanges[ProtocolTHold].min;
    doubleConfig.maxValue = protocolTimeRanges[ProtocolTHold].max;
    protocolTimeCoders[ProtocolTHold] = new DoubleTwosCompCoder(doubleConfig);
    doubleConfig.initialByte = 60;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 28;
    doubleConfig.resolution = protocolTimeRanges[ProtocolTPulse].step;
    doubleConfig.minValue = protocolTimeRanges[ProtocolTPulse].min;
    doubleConfig.maxValue = protocolTimeRanges[ProtocolTPulse].max;
    protocolTimeCoders[ProtocolTPulse] = new DoubleTwosCompCoder(doubleConfig);
    doubleConfig.initialByte = 66;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 28;
    doubleConfig.resolution = protocolTimeRanges[ProtocolTStep].step;
    doubleConfig.minValue = protocolTimeRanges[ProtocolTStep].min;
    doubleConfig.maxValue = protocolTimeRanges[ProtocolTStep].max;
    protocolTimeCoders[ProtocolTStep] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 76;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 28;
    doubleConfig.resolution = protocolTimeRanges[ProtocolTRamp].step;
    doubleConfig.minValue = protocolTimeRanges[ProtocolTRamp].min;
    doubleConfig.maxValue = protocolTimeRanges[ProtocolTRamp].max;
    protocolTimeCoders[ProtocolTRamp] = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 74;
    doubleConfig.initialBit = 2;
    doubleConfig.bitsNum = 10;
    doubleConfig.resolution = protocolTimeRanges[ProtocolTPe].step;
    doubleConfig.minValue = protocolTimeRanges[ProtocolTPe].min;
    doubleConfig.maxValue = protocolTimeRanges[ProtocolTPe].max;
    protocolTimeCoders[ProtocolTPe] = new DoubleTwosCompCoder(doubleConfig);

    /*! Protocol Adimensionals */
    protocolAdimensionalCoders.resize(ProtocolAdimensionalsNum);
    doubleConfig.initialByte = 70;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 10;
    doubleConfig.resolution = protocolAdimensionalRanges[ProtocolN].step;
    doubleConfig.minValue = protocolAdimensionalRanges[ProtocolN].min;
    doubleConfig.maxValue = protocolAdimensionalRanges[ProtocolN].max;
    protocolAdimensionalCoders[ProtocolN] = new DoubleTwosCompCoder(doubleConfig);
    doubleConfig.initialByte = 72;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 10;
    doubleConfig.resolution = protocolAdimensionalRanges[ProtocolNR].step;
    doubleConfig.minValue = protocolAdimensionalRanges[ProtocolNR].min;
    doubleConfig.maxValue = protocolAdimensionalRanges[ProtocolNR].max;
    protocolAdimensionalCoders[ProtocolNR] = new DoubleTwosCompCoder(doubleConfig);

    boolConfig.initialByte = 2;
    boolConfig.initialBit = 1;
    boolConfig.bitsNum = 1;
    dacExtFilterCoder = new BoolArrayCoder(boolConfig);

    /*! Voltage offsets */
    voltageOffsetCoders.resize(currentChannelsNum);
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = protocolVoltageRanges[ProtocolVHold].step;
    doubleConfig.minValue = protocolVoltageRanges[ProtocolVHold].min;
    doubleConfig.maxValue = protocolVoltageRanges[ProtocolVHold].max;
    for (uint16_t channelIdx = 0; channelIdx < currentChannelsNum; channelIdx++) {
        doubleConfig.initialByte = 18+2*channelIdx;
        voltageOffsetCoders[channelIdx] = new DoubleSignAbsCoder(doubleConfig);
    }

    /*! Insertion pulse */
    doubleConfig.initialByte = 52;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 11;
    doubleConfig.resolution = insertionPulseVoltageRange.step;
    doubleConfig.minValue = insertionPulseVoltageRange.min;
    doubleConfig.maxValue = insertionPulseVoltageRange.max;
    insertionPulseVoltageCoder = new DoubleSignAbsCoder(doubleConfig);
    doubleConfig.initialByte = 64;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 14;
    doubleConfig.resolution = insertionPulseDurationRange.step;
    doubleConfig.minValue = insertionPulseDurationRange.min;
    doubleConfig.maxValue = insertionPulseDurationRange.max;
    insertionPulseDurationCoder = new DoubleTwosCompCoder(doubleConfig);
    boolConfig.initialByte = 9;
    boolConfig.initialBit = 5;
    boolConfig.bitsNum = 1;
    insertionPulseApplyCoder = new BoolArrayCoder(boolConfig);

    /* LED */
    boolConfig.initialByte = 5;
    boolConfig.initialBit = 6;
    boolConfig.bitsNum = 1;
    ledsCoders.resize(ledsNum);
    ledsCoders[LedGreen] = new BoolArrayCoder(boolConfig);

    /*! Dac ext protocols */
    customTriggersCoders.resize(CustomTriggersNum);
    boolConfig.initialByte = 9;
    boolConfig.initialBit = 6;
    boolConfig.bitsNum = 1;
    customTriggersCoders[CustomTriggerDacExtProtocolStart] = new BoolArrayCoder(boolConfig);

    customOptionsCoders.resize(CustomOptionsNum);
    boolConfig.initialByte = 4;
    boolConfig.initialBit = 0;
    boolConfig.bitsNum = 2;
    customOptionsCoders[CustomOptionDacExtProtocol] = new BoolArrayCoder(boolConfig);

    customDoublesCoders.resize(CustomDoublesNum);
    doubleConfig.initialByte = 97;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtConstV].step;
    doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtConstV].max;
    doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtConstV].min;
    customDoublesCoders[CustomDoubleDacExtConstV] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 100;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtSquareVHigh].step;
    doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtSquareVHigh].max;
    doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtSquareVHigh].min;
    customDoublesCoders[CustomDoubleDacExtSquareVHigh] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 103;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtSquareVLow].step;
    doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtSquareVLow].max;
    doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtSquareVLow].min;
    customDoublesCoders[CustomDoubleDacExtSquareVLow] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 106;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 32;
    doubleConfig.resolution = customDoublesRanges[CustomDoubleDacExtSquareT].step;
    doubleConfig.minValue = customDoublesRanges[CustomDoubleDacExtSquareT].min;
    doubleConfig.maxValue = customDoublesRanges[CustomDoubleDacExtSquareT].max;
    customDoublesCoders[CustomDoubleDacExtSquareT] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 114;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 7;
    doubleConfig.resolution = customDoublesRanges[CustomDoubleDacExtSquareN].step;
    doubleConfig.minValue = customDoublesRanges[CustomDoubleDacExtSquareN].min;
    doubleConfig.maxValue = customDoublesRanges[CustomDoubleDacExtSquareN].max;
    customDoublesCoders[CustomDoubleDacExtSquareN] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 86;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtRampVInit].step;
    doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtRampVInit].max;
    doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtRampVInit].min;
    customDoublesCoders[CustomDoubleDacExtRampVInit] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 89;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtRampVFinal].step;
    doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtRampVFinal].max;
    doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtRampVFinal].min;
    customDoublesCoders[CustomDoubleDacExtRampVFinal] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 92;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 35;
    doubleConfig.resolution = customDoublesRanges[CustomDoubleDacExtRampT].step;
    doubleConfig.minValue = customDoublesRanges[CustomDoubleDacExtRampT].min;
    doubleConfig.maxValue = customDoublesRanges[CustomDoubleDacExtRampT].max;
    customDoublesCoders[CustomDoubleDacExtRampT] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 115;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtRampVThreshold].step;
    doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtRampVThreshold].max;
    doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtRampVThreshold].min;
    customDoublesCoders[CustomDoubleDacExtRampVThreshold] = new DoubleOffsetBinaryCoder(doubleConfig);

    doubleConfig.initialByte = 111;
    doubleConfig.initialBit = 0;
    doubleConfig.bitsNum = 16;
    doubleConfig.resolution = customDoublesRanges[CustomDoubleDacExtRampIThreshold].step;
    doubleConfig.minValue = customDoublesRanges[CustomDoubleDacExtRampIThreshold].min;
    doubleConfig.maxValue = customDoublesRanges[CustomDoubleDacExtRampIThreshold].max;
    customDoublesCoders[CustomDoubleDacExtRampIThreshold] = new DoubleTwosCompCoder(doubleConfig);

    /*! Device specific controls */

    /******************\
     * Default status *
    \******************/

    txStatus.resize(txDataBytes);

    int txStatusIdx = 0;
    txStatus[txStatusIdx++] = txSyncWord; // HDR
    txStatus[txStatusIdx++] = 0x30; // CFG0
    txStatus[txStatusIdx++] = 0x03; // CFG1
    txStatus[txStatusIdx++] = 0x00; // CFG2
    txStatus[txStatusIdx++] = 0x00; // CFG3
    txStatus[txStatusIdx++] = 0x00; // CFG4
    txStatus[txStatusIdx++] = 0x00; // CFG5
    txStatus[txStatusIdx++] = 0x00; // CFG6
    txStatus[txStatusIdx++] = 0x00; // CFG7
    txStatus[txStatusIdx++] = 0x00; // CFG8
    txStatus[txStatusIdx++] = 0x00; // CFG9
    txStatus[txStatusIdx++] = 0x00; // CFG10
    txStatus[txStatusIdx++] = 0x00; // CFG11
    txStatus[txStatusIdx++] = 0x00; // CFG12
    txStatus[txStatusIdx++] = 0x00; // CFG13
    txStatus[txStatusIdx++] = 0x00; // CFG14
    txStatus[txStatusIdx++] = 0x00; // Vhold
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs1
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs2
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs3
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs4
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs5
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs6
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs7
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs8
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs9
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs10
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs11
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs12
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs13
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs14
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs15
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VOfs14
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VPulse
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VInsPulse
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VStep
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // THold
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // TPulse
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // TInsPulse
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // TStep
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // N
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // NR
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // Triangular
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // TRamp
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // Vfinal
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // VInit
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // V0 ramp
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // V1 ramp
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // T ramp
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x20; // V const
    txStatus[txStatusIdx++] = 0x4e;
    txStatus[txStatusIdx++] = 0x01;
    txStatus[txStatusIdx++] = 0x00; // V0 square
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // V1 square
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // T square
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // I thresh
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00; // N square
    txStatus[txStatusIdx++] = 0x00; // V thresh
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x00;
    txStatus[txStatusIdx++] = 0x02; // Conditioning channel (1-based)
}

ErrorCodes_t MessageDispatcher_e16HC_CDB_PCBV01_FWV03::setGpRange(uint16_t gpRangeIdx, uint16_t channelIdx, bool applyFlag) {
    if (channelIdx == 0) { /*! Channel 0 contains the voltage reference range */
        MessageDispatcher::setVoltageReferenceRange(gpRangeIdx, false);

        customDoublesRanges[CustomDoubleDacExtConstV] = voltageReferenceRangesArrayOB[gpRangeIdx];
        customDoublesRanges[CustomDoubleDacExtSquareVHigh] = voltageReferenceRangesArrayOB[gpRangeIdx];
        customDoublesRanges[CustomDoubleDacExtSquareVLow] = voltageReferenceRangesArrayOB[gpRangeIdx];
        customDoublesRanges[CustomDoubleDacExtRampVInit] = voltageReferenceRangesArrayOB[gpRangeIdx];
        customDoublesRanges[CustomDoubleDacExtRampVFinal] = voltageReferenceRangesArrayOB[gpRangeIdx];
        customDoublesRanges[CustomDoubleDacExtRampVThreshold] = voltageReferenceRangesArrayOB[gpRangeIdx];

        DoubleCoder::CoderConfig_t doubleConfig;
        doubleConfig.initialByte = 97;
        doubleConfig.initialBit = 0;
        doubleConfig.bitsNum = 16;
        doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtConstV].step;
        doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtConstV].max;
        doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtConstV].min;
        customDoublesCoders[CustomDoubleDacExtConstV] = new DoubleOffsetBinaryCoder(doubleConfig);

        doubleConfig.initialByte = 100;
        doubleConfig.initialBit = 0;
        doubleConfig.bitsNum = 16;
        doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtSquareVHigh].step;
        doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtSquareVHigh].max;
        doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtSquareVHigh].min;
        customDoublesCoders[CustomDoubleDacExtSquareVHigh] = new DoubleOffsetBinaryCoder(doubleConfig);

        doubleConfig.initialByte = 103;
        doubleConfig.initialBit = 0;
        doubleConfig.bitsNum = 16;
        doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtSquareVLow].step;
        doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtSquareVLow].max;
        doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtSquareVLow].min;
        customDoublesCoders[CustomDoubleDacExtSquareVLow] = new DoubleOffsetBinaryCoder(doubleConfig);

        doubleConfig.initialByte = 86;
        doubleConfig.initialBit = 0;
        doubleConfig.bitsNum = 16;
        doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtRampVInit].step;
        doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtRampVInit].max;
        doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtRampVInit].min;
        customDoublesCoders[CustomDoubleDacExtRampVInit] = new DoubleOffsetBinaryCoder(doubleConfig);

        doubleConfig.initialByte = 89;
        doubleConfig.initialBit = 0;
        doubleConfig.bitsNum = 16;
        doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtRampVFinal].step;
        doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtRampVFinal].max;
        doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtRampVFinal].min;
        customDoublesCoders[CustomDoubleDacExtRampVFinal] = new DoubleOffsetBinaryCoder(doubleConfig);

        doubleConfig.initialByte = 115;
        doubleConfig.initialBit = 0;
        doubleConfig.bitsNum = 16;
        doubleConfig.resolution = -customDoublesRanges[CustomDoubleDacExtRampVThreshold].step;
        doubleConfig.minValue = -customDoublesRanges[CustomDoubleDacExtRampVThreshold].max;
        doubleConfig.maxValue = -customDoublesRanges[CustomDoubleDacExtRampVThreshold].min;
        customDoublesCoders[CustomDoubleDacExtRampVThreshold] = new DoubleOffsetBinaryCoder(doubleConfig);
    }
    return MessageDispatcher::setGpRange(gpRangeIdx, channelIdx, applyFlag);
}

void MessageDispatcher_e16HC_CDB_PCBV01_FWV03::initializeDevice() {
    this->setGpRange(defaultGpRangesIdx[GpChannelVoltageReference], GpChannelVoltageReference, false);
    this->setSamplingRate(defaultSamplingRateIdx, false);

    this->digitalOffsetCompensation(currentChannelsNum, false);
    this->switchChannelOn(currentChannelsNum, true, false);

    this->resetDevice();
    std::this_thread::sleep_for(std::chrono::milliseconds(10));

    this->setCustomOption(CustomOptionDacExtProtocol, 0, false);
    this->setCustomDouble(CustomDoubleDacExtConstV, 0.0, false);
    this->setCustomTrigger(CustomTriggerDacExtProtocolStart);

    MessageDispatcher::initializeDevice();
}

bool MessageDispatcher_e16HC_CDB_PCBV01_FWV03::checkProtocolValidity(string &message) {
    bool validFlag = true;
    message = "Valid protocol";
    switch (selectedProtocol) {
    case ProtocolConstant:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]))) {
            validFlag = false;
            message = "Vhold\nmust be within [-500,500]mV";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolTriangular:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPk]))) {
            validFlag = false;
            message = "Vhold+Vamp\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]-selectedProtocolVoltage[ProtocolVPk]))) {
            validFlag = false;
            message = "Vhold-Vamp\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange2_10ms].includes(selectedProtocolTime[ProtocolTPe]))) {
            validFlag = false;
            message = "TPeriod\nmust be within [1,1000]ms";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolSquareWave:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPulse]))) {
            validFlag = false;
            message = "Vhold+Vpulse\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]-selectedProtocolVoltage[ProtocolVPulse]))) {
            validFlag = false;
            message = "Vhold-Vpulse\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1to2_28].includes(selectedProtocolTime[ProtocolTPulse]))) {
            validFlag = false;
            message = "Tpulse\nmust be within [1, 200e6]ms";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolConductance:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPulse]))) {
            validFlag = false;
            message = "Vhold+Vpulse\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPulse]+
                                                                                    selectedProtocolVoltage[ProtocolVStep]*(selectedProtocolAdimensional[ProtocolN].value-1.0)))) {
            validFlag = false;
            message = "Vhold+Vpulse+Vstep(N-1)\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]-selectedProtocolVoltage[ProtocolVPulse]))) {
            validFlag = false;
            message = "Vhold-Vpulse\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]-selectedProtocolVoltage[ProtocolVPulse]-
                                                                                    selectedProtocolVoltage[ProtocolVStep]*(selectedProtocolAdimensional[ProtocolN].value-1.0)))) {
            validFlag = false;
            message = "Vhold-Vpulse-Vstep(N-1)\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1to2_28].includes(selectedProtocolTime[ProtocolTPulse]))) {
            validFlag = false;
            message = "Tpulse\nmust be within [1, 200e6]ms";

        } else if (!(selectedProtocolAdimensional[ProtocolN].value > 0)) {
            validFlag = false;
            message = "N\nmust be at least 1";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolVariableAmplitude:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]))) {
            validFlag = false;
            message = "Vhold\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPulse]))) {
            validFlag = false;
            message = "Vhold+Vpulse\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPulse]+
                                                                                    selectedProtocolVoltage[ProtocolVStep]*(selectedProtocolAdimensional[ProtocolN].value-1.0)))) {
            validFlag = false;
            message = "Vhold+Vpulse+Vstep(N-1)\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1to2_28].includes(selectedProtocolTime[ProtocolTPulse]))) {
            validFlag = false;
            message = "Tpulse\nmust be within [1, 200e6]ms";

        } else if (!(selectedProtocolAdimensional[ProtocolN].value > 0)) {
            validFlag = false;
            message = "N\nmust be at least 1";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolVariableDuration:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]))) {
            validFlag = false;
            message = "Vhold\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]+selectedProtocolVoltage[ProtocolVPulse]))) {
            validFlag = false;
            message = "Vhold+Vpulse\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1to2_28].includes(selectedProtocolTime[ProtocolTPulse]))) {
            validFlag = false;
            message = "Tpulse\nmust be within [1, 200e6]ms";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRangeSigned2_27].includes(selectedProtocolTime[ProtocolTStep]))) {
            validFlag = false;
            message = "Tstep\nmust be within [-100e6, 100e6]ms";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1orMore].includes(selectedProtocolTime[ProtocolTPulse]+
                                                                                selectedProtocolTime[ProtocolTStep]*(selectedProtocolAdimensional[ProtocolN].value-1.0)))) {
            validFlag = false;
            message = "Tpulse+Tstep(N-1)\nmust be at least 1ms";

        } else if (!(selectedProtocolAdimensional[ProtocolN].value > 0)) {
            validFlag = false;
            message = "N\nmust at least 1";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolRamp:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]))) {
            validFlag = false;
            message = "Vhold\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVFinal]))) {
            validFlag = false;
            message = "Vfinal\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVInit]))) {
            validFlag = false;
            message = "Vinit\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1to2_25].includes(selectedProtocolTime[ProtocolTRamp]))) {
            validFlag = false;
            message = "Tramp\nmust be within [1, 30e6]ms";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;

    case ProtocolCyclicVoltammetry:
        if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVHold]))) {
            validFlag = false;
            message = "Vhold\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVFinal]))) {
            validFlag = false;
            message = "Vfinal\nmust be within [-500,500]mV";

        } else if (!(protocolVoltageRangesArray[ProtocolVoltageRange500mV].includes(selectedProtocolVoltage[ProtocolVInit]))) {
            validFlag = false;
            message = "Vinit\nmust be within [-500,500]mV";

        } else if (!(protocolTimeRangesArray[ProtocolTimeRange1to2_25].includes(selectedProtocolTime[ProtocolTRamp]))) {
            validFlag = false;
            message = "Tramp\nmust be within [1, 30e6]ms";

        } else if (!(selectedProtocolAdimensional[ProtocolN].value > 0)) {
            validFlag = false;
            message = "N\nmust at least 1";

        } else {
            validFlag = true;
            message = "Valid protocol";
        }
        break;
    }
    return validFlag;
}

ErrorCodes_t MessageDispatcher_e16HC_CDB_PCBV01_FWV03::updateVoltageOffsetCompensations(vector <Measurement_t> &offsets) {
    offsets.resize(currentChannelsNum);
    for (int idx = 0; idx < currentChannelsNum; idx++) {
        offsets[idx] = voltageOffsetCompensationGain*(double)(infoStruct.offset[idx]);
    }
    return Success;
}
