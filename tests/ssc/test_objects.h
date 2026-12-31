/* Test storage only. No protocol, state machine, wire ABI or dictionary. */
#if defined(__XC_DSC__) || !defined(SHAFT_RL40)
#error "Host RL40 tests only"
#endif
typedef uint16_t UINT16;
typedef unsigned char UCHAR;
enum { MAX_AXES=2, MAX_PD_INPUT_SIZE=26, MAX_PD_OUTPUT_SIZE=26,
       DEFTYPE_INTEGER16=1, ACCESS_READWRITE=2, OBJACCESS_RXPDOMAPPING=4,
       OBJCODE_VAR=1, ALSTATUSCODE_NOVALIDOUTPUTS=1, CSV_CSP_MODULE_ID=1,
       SYNCTYPE_FREERUNSUPP=1, SYNCTYPE_DCSYNC0SUPP=2, STATE_OP=8,
       STATE_OPERATION_ENABLED=1, STATUSWORD_DRIVE_FOLLOWS_COMMAND=4096 };
typedef struct { int type, bits, access; } TSDOINFOENTRYDESC;
typedef struct {
    unsigned Index, ObjDesc[2];
    const TSDOINFOENTRYDESC *pEntryDesc;
    const UCHAR *pName;
    void *pVarPtr;
} TOBJECT;
static int COE_AddObjectToDic(TOBJECT *entry) { return !entry->pVarPtr; }
typedef struct { unsigned u16SubIndex0, aEntries[5]; } map_t;
static map_t sRxPDOassign, sTxPDOassign, sConfiguredModuleIdentList,
             sDetectedModuleIdentList, sModuleProfileInfo;
typedef struct {
    map_t sRxPDOMap0, sTxPDOMap0;
    int32_t objPositionActualValue, objVelocityActualValue, objTargetPosition, objTargetVelocity;
    uint16_t objControlWord, objStatusWord, objErrorCode, objSupportedDriveModes;
    int16_t objTorqueActualValue, objQuickStopOptionCode;
    int8_t objModesOfOperation, objModesOfOperationDisplay;
} CiA402Objects;
typedef struct {
    CiA402Objects Objects;
    unsigned u32CycleTime, i16State, u16PendingOptionCode;
    bool bAxisIsActive, bAxisFunctionEnabled;
} TCiA402Axis;
static struct { unsigned u16SyncTypesSupported, u32Sync0CycleTime; } sSyncManOutPar, sSyncManInPar;
static UINT16 nPdInputSize, nPdOutputSize, nAlStatus = STATE_OP;
static bool bEcatOutputUpdateRunning = true;
