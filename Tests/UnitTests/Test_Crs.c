/**
 * \author Mr.Nobody
 * \file Test_Crs.c
 * \ingroup Crs
 * \brief Unit tests of Clock Recovery System (CRS) module.
 *
 * Crs.c and Crs_Reg.c are compiled unchanged, CRS registers are emulated by RegMem,
 * RCC (peripheral clock, HSIUSB48 state), NVIC and GPIO modules are mocked by CMock.
 *
 * The CRS exists on the STM32C071 only. Every test is defined on every device line (the test runner
 * generator ignores preprocessor conditions): the body of a test that needs the CRS is ignored on the
 * lines without it, where the "not available" tests run instead (every public function returns the
 * module error value, no other module is called - the RCC, NVIC and GPIO mocks report any unexpected
 * call). The version test runs on every line.
 *
 * Values used by the tests (target 48 MHz):
 * - USB start of frame 1 kHz: 48000 ticks, reload 47999, error limit 27 ticks (0.11 % step / 2 = 26.4 rounded up).
 * - LSE 32768 Hz: 1465 ticks (48 MHz / 32768 = 1464.8), reload 1464, error limit 1 tick.
 *
 * \note Limitations of the register emulation (RegMem registers are plain memory):
 *       - The counter does not run, tests preset the status register (flags, FECAP, FEDIR).
 *       - The flags are cleared by writing 1 to CRS_ICR on HW. The emulated ICR keeps the last
 *         written value, tests check the value written by the module (acknowledged flags), the
 *         flags in CRS_ISR stay set. SWSYNC is cleared by HW, in the emulation it stays set.
 *       - CEN write protection of CRS_CFGR and the read-only TRIM during the automatic trimming
 *         are not emulated, the module checks both before it writes.
 *       - A register value which HW would not accept (read-back mismatch) is created by the HW
 *         model of RegMem (UtCrs_HwModel_xxx), which runs after every store.
 *       - Every test case is executed in its own process (CTest), the runtime data of the
 *         module start from the reset state in every test.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "RegMem.h"                         /* Register memory emulation      */
#include "Crs_Port.h"                       /* Module under test              */
#include "MockRcc_Port.h"                   /* RCC module mock                */
#include "MockNvic_Port.h"                  /* NVIC module mock               */
#include "MockGpio_Port.h"                  /* GPIO module mock               */
#include "Stm32.h"                          /* CRS registers definition       */
/* ============================= TYPEDEFS =================================== */

/** \brief Event with the flags to preset and the expected result of its acknowledgement */
typedef struct
{
    crs_EventMask_t Event;      /**< Event selected for the acknowledgement                  */
    uint32_t        IsrFlags;   /**< Flags of the event preset in CRS_ISR                    */
    uint32_t        ErrorTicks; /**< Captured error preset in CRS_ISR (FECAP)                */
    uint32_t        IcrValue;   /**< Expected value of CRS_ICR (the acknowledged flags)      */
    crs_SyncState_t State;      /**< Expected stored state after the evaluation              */
}   utCrs_EventItem_t;


/** \brief Registers of the module recorded before a call which shall not write any of them */
typedef struct
{
    uint32_t Cr;   /**< CRS_CR   */
    uint32_t Cfgr; /**< CRS_CFGR */
    uint32_t Isr;  /**< CRS_ISR  */
    uint32_t Icr;  /**< CRS_ICR  */
}   utCrs_Regs_t;

/* ======================= FORWARD DECLARATIONS ============================= */

#if defined(CRS)
static nvic_RequestState_t  UtCrs_NvicSetHandlerStub        ( nvic_PeriphIrqList_t irqId,
                                                              const nvic_IsrCallback_t irqHandler,
                                                              int callCnt );
static nvic_RequestState_t  UtCrs_NvicSetHandlerErrorStub   ( nvic_PeriphIrqList_t irqId,
                                                              const nvic_IsrCallback_t irqHandler,
                                                              int callCnt );
static void                 UtCrs_ExpectedSyncCallback      ( void );
static void                 UtCrs_SyncOkCallback            ( void );
static void                 UtCrs_SyncWarningCallback       ( void );
static void                 UtCrs_ErrorCallback             ( crs_Error_t errorMask );

static crs_Config_t         UtCrs_Get_Config                ( void );
static crs_Config_t         UtCrs_Get_IrqConfig             ( void );
static uint32_t             UtCrs_Get_Cfgr                  ( uint32_t srcDivPol,
                                                              uint32_t errorLimit,
                                                              uint32_t reload );

static void                 UtCrs_Expect_Init               ( crs_FunctionState_t irqState );
static void                 UtCrs_Expect_Deinit             ( void );
static void                 UtCrs_Expect_InitFailure        ( void );
static void                 UtCrs_Expect_Hsi48              ( rcc_FunctionState_t oscState,
                                                              rcc_RequestState_t reqState );

static void                 UtCrs_Init_Default              ( void );
static void                 UtCrs_Init_Irq                  ( const crs_Config_t * const config );
static void                 UtCrs_Init_Running              ( void );
static void                 UtCrs_Init_IrqRunning           ( const crs_Config_t * const config );
static void                 UtCrs_Start                     ( void );
static void                 UtCrs_Set_Events                ( uint32_t isrFlags, uint32_t errorTicks );

static void                 UtCrs_HwModel_ReloadNotKept     ( void );
static void                 UtCrs_HwModel_TrimNotKept       ( void );
static void                 UtCrs_HwModel_IrqEnableNotKept  ( void );
static void                 UtCrs_HwModel_StartNotKept      ( void );
static void                 UtCrs_HwModel_StopNotKept       ( void );

static void                 UtCrs_HwModel_CountStores       ( void );
static void                 UtCrs_Start_NoWriteCheck        ( void );
static void                 UtCrs_Assert_NoWrite            ( void );
#endif /* CRS */

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Message of the tests ignored on the device lines without the CRS peripheral */
#define UT_CRS_NO_CRS_MSG                   "MCU without CRS"

/** Message of the "not available" tests ignored on the device lines with the CRS peripheral */
#define UT_CRS_HAS_CRS_MSG                  "CRS exists: the not available behaviour applies to the lines without CRS"

/** Value of the output parameters before a refused call (must stay unchanged) */
#define UT_CRS_OUTPUT_PRESET                ( 0x5Au )

/** Expected version of the module */
#define UT_CRS_VERSION_MAJOR                ( 0u )
#define UT_CRS_VERSION_MINOR                ( 1u )
#define UT_CRS_VERSION_PATCH                ( 0u )

/** Count of the items of an array */
#define UT_CRS_COUNT( array )               ( sizeof( array ) / sizeof( ( array )[ 0u ] ) )

/** Count of the synchronization sources (USB start of frame, LSE, pin) */
#define UT_CRS_SYNC_SRC_CNT                 ( 3u )

/** Frequency error captured by the hardware, small values (ticks) */
#define UT_CRS_ERROR_ONE_TICK               ( 1u )
#define UT_CRS_ERROR_SMALL                  ( 10u )

/** Target frequency used by tests */
#define UT_CRS_TARGET_HZ                    ( 48000000u )

/** Lowest and highest accepted target frequency (+-6 % of 48 MHz, minimum trimming coverage of DS14693) */
#define UT_CRS_TARGET_MIN_HZ                ( 45120000u )
#define UT_CRS_TARGET_MAX_HZ                ( 50880000u )

/** Synchronization frequency of the USB start of frame */
#define UT_CRS_USB_SYNC_HZ                  ( 1000u )

/** Reload value and error limit of the 1 kHz synchronization (48000 ticks) */
#define UT_CRS_USB_RELOAD                   ( 47999u )
#define UT_CRS_USB_ERROR_LIMIT              ( 27u )

/** Synchronization frequency of the LSE oscillator */
#define UT_CRS_LSE_SYNC_HZ                  ( 32768u )

/** Reload value and error limit of the 32768 Hz synchronization (1465 ticks) */
#define UT_CRS_LSE_RELOAD                   ( 1464u )
#define UT_CRS_LSE_ERROR_LIMIT              ( 1u )

/** Synchronization frequency of the LSE divided by 4 (8192 Hz), 5859 ticks */
#define UT_CRS_LSE_DIV4_SYNC_HZ             ( 8192u )
#define UT_CRS_LSE_DIV4_RELOAD              ( 5858u )
#define UT_CRS_LSE_DIV4_ERROR_LIMIT         ( 4u )

/** Lowest accepted synchronization frequency (65484 ticks, reload 65483) */
#define UT_CRS_SYNC_MIN_HZ                  ( 733u )
#define UT_CRS_SYNC_MIN_RELOAD              ( 65483u )
#define UT_CRS_SYNC_MIN_ERROR_LIMIT         ( 37u )

/** Synchronization frequency which needs more than 65536 ticks (65574) */
#define UT_CRS_SYNC_BELOW_MIN_HZ            ( 732u )

/** Highest accepted synchronization frequency (130 ticks, reload 129 = 128 * limit + 1) */
#define UT_CRS_SYNC_MAX_HZ                  ( 369000u )
#define UT_CRS_SYNC_MAX_RELOAD              ( 129u )
#define UT_CRS_SYNC_MAX_ERROR_LIMIT         ( 1u )

/** Synchronization frequency with reload 128, which is not higher than 128 * limit */
#define UT_CRS_SYNC_ABOVE_MAX_HZ            ( 372000u )

/** Start trim used by tests */
#define UT_CRS_START_TRIM                   ( 40u )

/** Trim value above the TRIM field */
#define UT_CRS_TRIM_OUT_OF_FIELD            ( 128u )

/** Highest trim value (7 bit TRIM field) */
#define UT_CRS_TRIM_MAX                     ( 127u )

/** Trim value after the reset of the hardware (the default of the configuration) */
#define UT_CRS_TRIM_DEFAULT                 ( 64u )

/** Interrupt priority used by tests */
#define UT_CRS_IRQ_PRIO                     ( 3u )

/** Items of the test of the single callback (index of the interrupt enable bit in the list of the test) */
#define UT_CRS_CALLBACK_ITEM_ERROR          ( 0u )
#define UT_CRS_CALLBACK_ITEM_SYNC_OK        ( 1u )
#define UT_CRS_CALLBACK_ITEM_SYNC_WARNING   ( 2u )

/** Frequency error captured by the hardware (ticks) */
#define UT_CRS_ERROR_BELOW_LIMIT            ( 26u )
#define UT_CRS_ERROR_AT_LIMIT               ( 27u )
#define UT_CRS_ERROR_LARGE                  ( 1234u )

/** Clear bits of all flags */
#define UT_CRS_ICR_ALL                      ( CRS_ICR_SYNCOKC | CRS_ICR_SYNCWARNC | CRS_ICR_ERRC | CRS_ICR_ESYNCC )

/** Interrupt enable bits of all sources */
#define UT_CRS_IRQ_ALL                      ( CRS_CR_SYNCOKIE | CRS_CR_SYNCWARNIE | CRS_CR_ERRIE | CRS_CR_ESYNCIE )

/** Bits of CRS_CR started by the trimming */
#define UT_CRS_CR_TRIMMING                  ( CRS_CR_AUTOTRIMEN | CRS_CR_CEN )

/** Error flags of the status register (without the summary flag ERRF) */
#define UT_CRS_ISR_ERRORS                   ( CRS_ISR_TRIMOVF | CRS_ISR_SYNCMISS | CRS_ISR_SYNCERR )

/** Flags of all events of the status register (with the summary flag ERRF) */
#define UT_CRS_ISR_ALL                      ( CRS_ISR_SYNCOKF | CRS_ISR_SYNCWARNF | CRS_ISR_ESYNCF | \
                                              CRS_ISR_ERRF | UT_CRS_ISR_ERRORS )

/** Event mask bits which are not events: the first bit above the events and the bit 31 */
#define UT_CRS_EVENT_ABOVE_ALL              ( 0x40u )
#define UT_CRS_EVENT_BIT_31                 ( 0x80000000u )

/* ========================== LOCAL VARIABLES =============================== */

#if defined(CRS)
/** ISR registered in NVIC */
static nvic_IsrCallback_t   utCrs_Isr;

/** Counts of callback calls */
static uint32_t             utCrs_ExpectedSyncCnt;
static uint32_t             utCrs_SyncOkCnt;
static uint32_t             utCrs_SyncWarningCnt;
static uint32_t             utCrs_ErrorCnt;

/** Error mask passed to the last error callback */
static crs_Error_t          utCrs_LastError;

/** Result of the request of the oscillator state returned by the RCC mock */
static rcc_FunctionState_t  utCrs_OscState;

/** Priority returned by the NVIC mock */
static nvic_IrqPrio_t       utCrs_NvicPrio;

/** Registers recorded by UtCrs_Start_NoWriteCheck() */
static utCrs_Regs_t         utCrs_RegsBefore;

/** Count of the stores to the registers (counted by the HW model UtCrs_HwModel_CountStores()) */
static volatile uint32_t    utCrs_StoreCnt;

/** Prescaler register values of the divider 1 ... 128 */
static const uint32_t       utCrs_PrescalerReg[ CRS_SYNC_PRESCALER_CNT ] =
{
    0u,
    CRS_CFGR_SYNCDIV_0,
    CRS_CFGR_SYNCDIV_1,
    ( CRS_CFGR_SYNCDIV_1 | CRS_CFGR_SYNCDIV_0 ),
    CRS_CFGR_SYNCDIV_2,
    ( CRS_CFGR_SYNCDIV_2 | CRS_CFGR_SYNCDIV_0 ),
    ( CRS_CFGR_SYNCDIV_2 | CRS_CFGR_SYNCDIV_1 ),
    CRS_CFGR_SYNCDIV,
};
#endif /* CRS */

/* ============================ TEST FIXTURE ================================ */

void setUp( void )
{
    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Reset() );

#if defined(CRS)
    utCrs_Isr             = CRS_NULL_PTR;
    utCrs_ExpectedSyncCnt = 0u;
    utCrs_SyncOkCnt       = 0u;
    utCrs_SyncWarningCnt  = 0u;
    utCrs_ErrorCnt        = 0u;
    utCrs_LastError       = CRS_ERROR_NONE;
    utCrs_OscState        = RCC_FUNCTION_INACTIVE;
    utCrs_NvicPrio        = 0u;

    Nvic_Set_PeriphIrq_Handler_Stub( UtCrs_NvicSetHandlerStub );
#endif /* CRS */
}


void tearDown( void )
{
    /* Mocks are verified by generated runner */
}

/* ========================== MODULE VERSION ================================ */

/**
 * \brief   Crs_Get_ModuleVersion() returns version of the module.
 *
 * \details Reads the module version structure.
 *
 * \par Expected results
 * - Version is 0.1.0 (Major 0, Minor 1, Patch 0).
 */
void Ut_Crs_Get_ModuleVersion_ReturnsVersion( void )
{
    crs_ModuleVersion_t version = Crs_Get_ModuleVersion();

    TEST_ASSERT_EQUAL_UINT8( UT_CRS_VERSION_MAJOR, version.Major );
    TEST_ASSERT_EQUAL_UINT8( UT_CRS_VERSION_MINOR, version.Minor );
    TEST_ASSERT_EQUAL_UINT8( UT_CRS_VERSION_PATCH, version.Patch );
}

/* =========================== DEFAULT CONFIG =============================== */

/**
 * \brief   Crs_Get_DefaultConfig() fills default configuration.
 *
 * \details Reads default configuration, then calls the function with CRS_NULL_PTR.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, USB start of frame 1 kHz, target 48 MHz, prescaler 1, rising edge,
 *   start trim 64, no callback, priority 0.
 * - CRS_NULL_PTR pointer: CRS_REQUEST_ERROR.
 */
void Ut_Crs_Get_DefaultConfig_ReturnsDefaults( void )
{
#if defined(CRS)
    crs_Config_t config;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_DefaultConfig( &config ) );

    TEST_ASSERT_EQUAL( CRS_SYNC_SRC_USB_SOF,         config.SyncSource );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_USB_SYNC_HZ,    config.SyncFrequency );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_TARGET_HZ,      config.TargetFrequency );
    TEST_ASSERT_EQUAL( CRS_SYNC_PRESCALER_DIV_1,     config.SyncPrescaler );
    TEST_ASSERT_EQUAL( CRS_SYNC_POLARITY_RISING,     config.SyncPolarity );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_TRIM_DEFAULT,   config.StartTrimming );
    TEST_ASSERT_NULL( config.ExpectedSyncIsr );
    TEST_ASSERT_NULL( config.SyncOkIsr );
    TEST_ASSERT_NULL( config.SyncWarningIsr );
    TEST_ASSERT_NULL( config.ErrorIsr );
    TEST_ASSERT_EQUAL_UINT32( 0u,                    config.IrqPriority );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_DefaultConfig( CRS_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================ LINES WITHOUT CRS =========================== */

/**
 * \brief   Crs_Init(), Crs_Deinit() and Crs_Get_DefaultConfig() refuse the request on the lines without the CRS.
 *
 * \details Calls the functions with a valid pointer and with CRS_NULL_PTR, then Crs_Task().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, the configuration is not filled, no module is called.
 * - Crs_Task() returns without any action.
 * - Ignored on the lines with the CRS.
 */
void Ut_Crs_LifeCycle_NoCrs_ReturnsError( void )
{
#if !defined(CRS)
    crs_Config_t config;

    config.TargetFrequency = UT_CRS_OUTPUT_PRESET;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( CRS_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Deinit() );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_DefaultConfig( CRS_NULL_PTR ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_OUTPUT_PRESET, config.TargetFrequency );

    Crs_Task();
#else
    TEST_IGNORE_MESSAGE( UT_CRS_HAS_CRS_MSG );
#endif /* !CRS */
}


/**
 * \brief   The trimming functions refuse the request on the lines without the CRS.
 *
 * \details Starts and stops the trimming, writes and reads the trim, generates the software
 *          synchronization.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, the output trim is not changed, no module is called.
 * - Ignored on the lines with the CRS.
 */
void Ut_Crs_Trimming_NoCrs_ReturnsError( void )
{
#if !defined(CRS)
    crs_Trimming_t trimming = UT_CRS_OUTPUT_PRESET;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimActive() );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimInactive() );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( UT_CRS_TRIM_DEFAULT ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( CRS_NULL_PTR ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_SoftwareSync() );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_OUTPUT_PRESET, trimming );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_HAS_CRS_MSG );
#endif /* !CRS */
}


/**
 * \brief   The state functions refuse the request on the lines without the CRS.
 *
 * \details Reads the synchronization state and the frequency error, acknowledges the events.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, the output state is not changed, no module is called.
 * - Ignored on the lines with the CRS.
 */
void Ut_Crs_SyncState_NoCrs_ReturnsError( void )
{
#if !defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_ERROR;
    crs_FreqError_t freqError = { .Ticks = UT_CRS_OUTPUT_PRESET, .Direction = CRS_ERROR_DIR_DOWN };

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_FrequencyError( &freqError ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_EventsClear( CRS_EVENT_ALL ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_OUTPUT_PRESET, freqError.Ticks );
    TEST_ASSERT_EQUAL( CRS_ERROR_DIR_DOWN, freqError.Direction );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_HAS_CRS_MSG );
#endif /* !CRS */
}


/**
 * \brief   The interrupt priority functions refuse the request on the lines without the CRS.
 *
 * \details Writes and reads the priority (the interrupt line of the CRS is the RCC line on these
 *          lines and belongs to the RCC module).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, the output priority is not changed, the NVIC mock is not called.
 * - Ignored on the lines with the CRS.
 */
void Ut_Crs_IrqPriority_NoCrs_ReturnsError( void )
{
#if !defined(CRS)
    crs_IrqPrio_t irqPrio = UT_CRS_OUTPUT_PRESET;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_IrqPriority( UT_CRS_IRQ_PRIO ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_IrqPriority( &irqPrio ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_IrqPriority( CRS_NULL_PTR ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_OUTPUT_PRESET, irqPrio );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_HAS_CRS_MSG );
#endif /* !CRS */
}


/**
 * \brief   Crs_InitSyncGpio() refuses every pin on the lines without the CRS.
 *
 * \details Initializes the unused pin and the pin of the other families (PB3, alternate function 10;
 *          the pin items of the module exist on the lines with the CRS only).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, the GPIO mock is not called.
 * - Ignored on the lines with the CRS.
 */
void Ut_Crs_InitSyncGpio_NoCrs_ReturnsError( void )
{
#if !defined(CRS)
    const crs_SyncPin_t pinPb3 = (crs_SyncPin_t)CRS_PIN_BIT_MASK_ENCODE( GPIO_PORT_B,
                                                                         GPIO_PIN_ID_3,
                                                                         GPIO_ALT_FUNC_10 );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_InitSyncGpio( CRS_SYNC_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_InitSyncGpio( pinPb3 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_HAS_CRS_MSG );
#endif /* !CRS */
}

/* =========================== SYNCHRONIZATION SOURCES ====================== */

/**
 * \brief   The list of the synchronization sources matches the device line.
 *
 * \details Compares the count of the list with the sources of the STM32C071: USB start of frame, LSE,
 *          CRS_SYNC pin (the fourth selection of the hardware is reserved).
 *
 * \par Expected results
 * - CRS_SYNC_SRC_CNT is 3.
 */
void Ut_Crs_SyncSourceList_Count_MatchesDeviceLine( void )
{
#if defined(CRS)
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_SYNC_SRC_CNT, (uint32_t)CRS_SYNC_SRC_CNT );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   The reserved selection of the synchronization source is never written.
 *
 * \details Initializes each source of the list and reads CRS_CFGR.SYNCSRC after every initialization.
 *
 * \par Expected results
 * - USB start of frame = 2, LSE = 1, pin = 0 (RM0490 table 34), the reserved value 3 never appears.
 */
void Ut_Crs_Init_EverySource_NeverSelectsReservedSyncSrc3( void )
{
#if defined(CRS)
    const crs_SyncSource_t sources[]  = { CRS_SYNC_SRC_USB_SOF, CRS_SYNC_SRC_LSE, CRS_SYNC_SRC_PIN };
    const uint32_t         expected[] = { CRS_CFGR_SYNCSRC_1, CRS_CFGR_SYNCSRC_0, 0u };

    for( uint32_t idx = 0u; UT_CRS_COUNT( sources ) > idx; idx++ )
    {
        crs_Config_t config = UtCrs_Get_Config();

        config.SyncSource = sources[ idx ];

        UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

        TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
        TEST_ASSERT_EQUAL_HEX32( expected[ idx ], CRS->CFGR & CRS_CFGR_SYNCSRC );

        UtCrs_Expect_Deinit();

        TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Deinit() );
    }
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================ INITIALIZATION ============================== */

/**
 * \brief   Crs_Init() with default configuration configures the USB start of frame.
 *
 * \details Initializes the default configuration (USB SOF, 1 kHz, 48 MHz). CRS clock is activated
 *          and the NVIC line is deactivated, no callback is configured.
 *
 * \par Expected results
 * - CRS_REQUEST_OK.
 * - CFGR: source USB, divider 1, rising edge, error limit 27, reload 47999.
 * - CR: TRIM 64, no interrupt enabled, trimming (CEN, AUTOTRIMEN) stopped.
 * - Flags cleared (ICR all clear bits).
 */
void Ut_Crs_Init_DefaultConfig_ConfiguresUsbSof( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UtCrs_Get_Cfgr( CRS_CFGR_SYNCSRC_1, UT_CRS_USB_ERROR_LIMIT, UT_CRS_USB_RELOAD ),
                             CRS->CFGR );
    TEST_ASSERT_EQUAL_UINT32( CRS_TRIMMING_DEFAULT, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );
    TEST_ASSERT_BITS_LOW( UT_CRS_IRQ_ALL, CRS->CR );
    TEST_ASSERT_BITS_LOW( UT_CRS_CR_TRIMMING, CRS->CR );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );
    TEST_ASSERT_NULL( utCrs_Isr );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() configures the LSE source with prescaler, falling edge and start trim.
 *
 * \details Initializes the LSE (32768 Hz divided by 4 = 8192 Hz), falling edge, start trim 40.
 *
 * \par Expected results
 * - CRS_REQUEST_OK.
 * - CFGR: source LSE, divider 4, falling edge, error limit 6, reload 5858 (5859 ticks).
 * - CR.TRIM = 40.
 */
void Ut_Crs_Init_LseDivided_ConfiguresSourceDividerPolarityAndTrim( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncSource    = CRS_SYNC_SRC_LSE;
    config.SyncFrequency = UT_CRS_LSE_DIV4_SYNC_HZ;
    config.SyncPrescaler = CRS_SYNC_PRESCALER_DIV_4;
    config.SyncPolarity  = CRS_SYNC_POLARITY_FALLING;
    config.StartTrimming = UT_CRS_START_TRIM;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UtCrs_Get_Cfgr( ( CRS_CFGR_SYNCSRC_0 | CRS_CFGR_SYNCDIV_1 | CRS_CFGR_SYNCPOL ),
                                             UT_CRS_LSE_DIV4_ERROR_LIMIT,
                                             UT_CRS_LSE_DIV4_RELOAD ),
                             CRS->CFGR );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_START_TRIM, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rounds the number of ticks to the nearest value.
 *
 * \details Initializes the LSE (32768 Hz): 48 MHz / 32768 = 1464.84 ticks.
 *
 * \par Expected results
 * - Reload 1464 (1465 ticks, not 1464), error limit 1 tick (1465 * 0.11 % / 2 = 0.81 rounded up).
 */
void Ut_Crs_Init_LseSource_RoundsTicksToNearest( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncSource    = CRS_SYNC_SRC_LSE;
    config.SyncFrequency = UT_CRS_LSE_SYNC_HZ;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UtCrs_Get_Cfgr( CRS_CFGR_SYNCSRC_0, UT_CRS_LSE_ERROR_LIMIT, UT_CRS_LSE_RELOAD ),
                             CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() selects the CRS_SYNC pin by SYNCSRC = 0.
 *
 * \details Initializes the source CRS_SYNC_SRC_PIN with 1 kHz.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, SYNCSRC = 0 (the field is cleared, also after another source was selected).
 */
void Ut_Crs_Init_PinSource_SelectsSyncSrc0( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( CRS_CFGR_SYNCSRC_1, CRS->CFGR & CRS_CFGR_SYNCSRC );

    config.SyncSource = CRS_SYNC_SRC_PIN;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR & CRS_CFGR_SYNCSRC );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() writes the divider of every prescaler item.
 *
 * \details Initializes the prescalers 1, 2, 4 ... 128 one after another (1 kHz, the synchronization
 *          frequency after the prescaler does not influence the divider field).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, SYNCDIV = 0 ... 7 for every item.
 */
void Ut_Crs_Init_AllPrescalers_WriteSyncDiv( void )
{
#if defined(CRS)
    for( uint32_t prescId = 0u; CRS_SYNC_PRESCALER_CNT > prescId; prescId++ )
    {
        crs_Config_t config = UtCrs_Get_Config();

        config.SyncPrescaler = (crs_SyncPrescaler_t)prescId;

        UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Init( &config ), "Prescaler item" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( utCrs_PrescalerReg[ prescId ],
                                         CRS->CFGR & CRS_CFGR_SYNCDIV,
                                         "Prescaler item" );
    }
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() accepts the lowest synchronization frequency.
 *
 * \details Initializes 733 Hz (65484 ticks, the longest period which fits the 16-bit counter).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, reload 65483, error limit 58.
 */
void Ut_Crs_Init_LowestSyncFrequency_FitsCounter( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncFrequency = UT_CRS_SYNC_MIN_HZ;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UtCrs_Get_Cfgr( CRS_CFGR_SYNCSRC_1, UT_CRS_SYNC_MIN_ERROR_LIMIT, UT_CRS_SYNC_MIN_RELOAD ),
                             CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() accepts the highest synchronization frequency.
 *
 * \details Initializes 369 kHz (130 ticks, reload 129 is the lowest one above 128 * error limit 1).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, reload 129, error limit 1.
 */
void Ut_Crs_Init_HighestSyncFrequency_ReloadAboveOutrange( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncFrequency = UT_CRS_SYNC_MAX_HZ;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( UtCrs_Get_Cfgr( CRS_CFGR_SYNCSRC_1, UT_CRS_SYNC_MAX_ERROR_LIMIT, UT_CRS_SYNC_MAX_RELOAD ),
                             CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() accepts the limits of the target frequency.
 *
 * \details Initializes the lowest (45.744 MHz) and the highest (50.256 MHz) target frequency with 1 kHz.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, reload 45743 and 50255 (the number of ticks of one period minus one).
 */
void Ut_Crs_Init_TargetFrequencyLimits_Accepted( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.TargetFrequency = UT_CRS_TARGET_MIN_HZ;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( ( UT_CRS_TARGET_MIN_HZ / UT_CRS_USB_SYNC_HZ ) - 1u, CRS->CFGR & CRS_CFGR_RELOAD );

    config.TargetFrequency = UT_CRS_TARGET_MAX_HZ;

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL_UINT32( ( UT_CRS_TARGET_MAX_HZ / UT_CRS_USB_SYNC_HZ ) - 1u, CRS->CFGR & CRS_CFGR_RELOAD );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rejects a synchronization frequency below the counter range.
 *
 * \details Initializes 732 Hz (65574 ticks, more than the 65536 of the 16-bit counter).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, no module is called (RCC, NVIC), no register is written.
 */
void Ut_Crs_Init_SyncFrequencyBelowCounterRange_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncFrequency = UT_CRS_SYNC_BELOW_MIN_HZ;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rejects a reload value not higher than the range of the missed synchronization.
 *
 * \details Initializes 372 kHz (129 ticks, reload 128 = 128 * error limit 1, the missed synchronization
 *          could not be told from a regular one).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, no module is called, no register is written.
 */
void Ut_Crs_Init_ReloadNotAboveOutrange_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncFrequency = UT_CRS_SYNC_ABOVE_MAX_HZ;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rejects synchronization frequency zero and above the target.
 *
 * \details Initializes 0 Hz (division by zero) and 0xFFFFFFFF Hz (zero ticks).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, no module is called, no register is written.
 */
void Ut_Crs_Init_SyncFrequencyZeroOrHuge_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncFrequency = 0u;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    config.SyncFrequency = UINT32_MAX;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rejects a target frequency outside the trimming coverage.
 *
 * \details Initializes the target 1 Hz below the lowest and 1 Hz above the highest accepted frequency
 *          and zero.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, no module is called, no register is written.
 */
void Ut_Crs_Init_TargetFrequencyOutOfCoverage_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.TargetFrequency = UT_CRS_TARGET_MIN_HZ - 1u;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    config.TargetFrequency = UT_CRS_TARGET_MAX_HZ + 1u;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    config.TargetFrequency = 0u;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rejects items out of their lists and the trim out of the field.
 *
 * \details Initializes the source, the prescaler and the polarity equal to the item count of the list
 *          and the start trim 128.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, no module is called, no register is written.
 */
void Ut_Crs_Init_ItemOutOfList_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.SyncSource = CRS_SYNC_SRC_CNT;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    config = UtCrs_Get_Config();
    config.SyncPrescaler = CRS_SYNC_PRESCALER_CNT;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    config = UtCrs_Get_Config();
    config.SyncPolarity = CRS_SYNC_POLARITY_CNT;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    config = UtCrs_Get_Config();
    config.StartTrimming = UT_CRS_TRIM_OUT_OF_FIELD;
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() rejects CRS_NULL_PTR configuration.
 *
 * \details Calls Crs_Init() with CRS_NULL_PTR pointer.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, RCC and NVIC not called.
 */
void Ut_Crs_Init_NullConfig_ReturnsError( void )
{
#if defined(CRS)
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( CRS_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() with callbacks configures and activates the interrupt.
 *
 * \details Initializes the configuration with all four callbacks and priority 3. NVIC priority and
 *          activation are expected, the handler is registered (stub).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, ISR registered in NVIC.
 * - CR: all four interrupt enable bits set, trimming stopped.
 */
void Ut_Crs_Init_AllCallbacks_ActivatesInterrupts( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    UtCrs_Expect_Init( CRS_FUNCTION_ACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_NOT_NULL( utCrs_Isr );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_IRQ_ALL, CRS->CR & UT_CRS_IRQ_ALL );
    TEST_ASSERT_BITS_LOW( UT_CRS_CR_TRIMMING, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() enables the interrupt of the configured callback only.
 *
 * \details Initializes the configuration with the error callback only, then with the OK callback
 *          only, the warning callback only and the expected synchronization callback only.
 *
 * \par Expected results
 * - CR enable bits: ERRIE, SYNCOKIE, SYNCWARNIE, ESYNCIE respectively (the other ones cleared).
 */
void Ut_Crs_Init_SingleCallback_EnablesOwnInterruptOnly( void )
{
#if defined(CRS)
    const uint32_t enableBits[] = { CRS_CR_ERRIE, CRS_CR_SYNCOKIE, CRS_CR_SYNCWARNIE, CRS_CR_ESYNCIE };

    for( uint32_t item = 0u; UT_CRS_COUNT( enableBits ) > item; item++ )
    {
        crs_Config_t config = UtCrs_Get_Config();

        config.IrqPriority = UT_CRS_IRQ_PRIO;

        if( UT_CRS_CALLBACK_ITEM_ERROR == item )
        {
            config.ErrorIsr = UtCrs_ErrorCallback;
        }
        else if( UT_CRS_CALLBACK_ITEM_SYNC_OK == item )
        {
            config.SyncOkIsr = UtCrs_SyncOkCallback;
        }
        else if( UT_CRS_CALLBACK_ITEM_SYNC_WARNING == item )
        {
            config.SyncWarningIsr = UtCrs_SyncWarningCallback;
        }
        else
        {
            config.ExpectedSyncIsr = UtCrs_ExpectedSyncCallback;
        }

        UtCrs_Expect_Init( CRS_FUNCTION_ACTIVE );

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Init( &config ), "Callback item" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( enableBits[ item ], CRS->CR & UT_CRS_IRQ_ALL, "Callback item" );
    }
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() without callback does not touch the interrupt configuration.
 *
 * \details Initializes the default configuration (interrupt priority 0 is not written).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, no NVIC priority, handler or activation call, enable bits cleared.
 */
void Ut_Crs_Init_NoCallback_InterruptNotUsed( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.IrqPriority = UT_CRS_IRQ_PRIO;

    CRS->CR = UT_CRS_IRQ_ALL;     /* Enabled by an earlier configuration */

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_NULL( utCrs_Isr );
    TEST_ASSERT_BITS_LOW( UT_CRS_IRQ_ALL, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() reports error of the CRS clock activation.
 *
 * \details Rcc_Set_PeriphActive() returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, NVIC not called, no register written.
 */
void Ut_Crs_Init_ClockError_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() refuses to change the configuration while the trimming runs.
 *
 * \details Presets CEN and AUTOTRIMEN (trimming started by another driver, for example the HSI48
 *          trimming of the RCC module), then CEN only and AUTOTRIMEN only.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, only the clock activation is requested, configuration register
 *   and trim not written, the module stays not initialized.
 */
void Ut_Crs_Init_TrimmingRunning_ReturnsErrorWithoutChange( void )
{
#if defined(CRS)
    const uint32_t runningBits[] = { UT_CRS_CR_TRIMMING, CRS_CR_CEN, CRS_CR_AUTOTRIMEN };

    for( uint32_t item = 0u; UT_CRS_COUNT( runningBits ) > item; item++ )
    {
        crs_Config_t config = UtCrs_Get_Config();

        CRS->CR = runningBits[ item ];

        Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_ERROR, Crs_Init( &config ), "Running bits" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( runningBits[ item ], CRS->CR, "Running bits" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( 0u, CRS->CFGR, "Running bits" );
    }

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimActive() );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() refuses to change the configuration while its own trimming runs.
 *
 * \details Initializes and starts the trimming, then initializes again.
 *
 * \par Expected results
 * - The second Crs_Init() returns CRS_REQUEST_ERROR, the trimming keeps running (CEN, AUTOTRIMEN set),
 *   the configuration is not changed.
 * - After Crs_Set_AutoTrimInactive() the configuration can be changed (CRS_REQUEST_OK).
 */
void Ut_Crs_Init_OwnTrimmingRunning_ReturnsErrorUntilStopped( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    UtCrs_Init_Running();

    config.SyncSource = CRS_SYNC_SRC_LSE;

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_CR_TRIMMING, CRS->CR & UT_CRS_CR_TRIMMING );
    TEST_ASSERT_EQUAL_HEX32( CRS_CFGR_SYNCSRC_1, CRS->CFGR & CRS_CFGR_SYNCSRC );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimInactive() );

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL_HEX32( CRS_CFGR_SYNCSRC_0, CRS->CFGR & CRS_CFGR_SYNCSRC );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() reports error of the NVIC deactivation and deinitializes the module.
 *
 * \details Nvic_Set_PeriphIrq_Inactive() returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized (NVIC deactivated again, CRS clock disabled), the
 *   configuration register is not written, the module is not initialized.
 */
void Ut_Crs_Init_NvicInactiveError_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_ERROR );
    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CFGR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( CRS_TRIMMING_DEFAULT ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() reports error of the NVIC handler registration.
 *
 * \details The handler stub of NVIC returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized, interrupt not activated, enable bits cleared.
 */
void Ut_Crs_Init_NvicHandlerError_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    Nvic_Set_PeriphIrq_Handler_Stub( UtCrs_NvicSetHandlerErrorStub );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_BITS_LOW( UT_CRS_IRQ_ALL, CRS->CR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( CRS_TRIMMING_DEFAULT ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() reports error of the NVIC priority.
 *
 * \details Nvic_Set_PeriphIrq_Prio() returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized, interrupt not activated, enable bits cleared.
 */
void Ut_Crs_Init_NvicPrioError_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, UT_CRS_IRQ_PRIO, NVIC_REQUEST_ERROR );
    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_BITS_LOW( UT_CRS_IRQ_ALL, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() reports error of the NVIC activation.
 *
 * \details Nvic_Set_PeriphIrq_Active() returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized, enable bits cleared again.
 */
void Ut_Crs_Init_NvicActiveError_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, UT_CRS_IRQ_PRIO, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_ERROR );
    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_BITS_LOW( UT_CRS_IRQ_ALL, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() verifies the configuration register by read-back.
 *
 * \details The HW model clears the reload field after every store.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized (NVIC deactivated again, CRS clock disabled).
 */
void Ut_Crs_Init_ConfigNotKept_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_ReloadNotKept ) );

    UtCrs_Expect_InitFailure();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &(crs_Trimming_t){ 0u } ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() verifies the start trim by read-back.
 *
 * \details The HW model clears the TRIM field after every store.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized.
 */
void Ut_Crs_Init_TrimNotKept_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.StartTrimming = UT_CRS_START_TRIM;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_TrimNotKept ) );

    UtCrs_Expect_InitFailure();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &(crs_Trimming_t){ 0u } ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Init() verifies the interrupt enable bits by read-back.
 *
 * \details The HW model clears the error interrupt enable bit after every store, the error callback
 *          is configured.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, module deinitialized, the interrupt is not activated in NVIC.
 */
void Ut_Crs_Init_IrqEnableNotKept_ReturnsErrorAndDeinitializes( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.ErrorIsr    = UtCrs_ErrorCallback;
    config.IrqPriority = UT_CRS_IRQ_PRIO;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_IrqEnableNotKept ) );

    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, UT_CRS_IRQ_PRIO, NVIC_REQUEST_OK );
    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================== DEINITIALIZATION ========================== */

/**
 * \brief   Crs_Deinit() stops the trimming and disables everything the module enabled.
 *
 * \details Initializes the module with callbacks, starts the trimming and deinitializes it.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, NVIC line deactivated, CRS clock disabled.
 * - CR: CEN, AUTOTRIMEN and all enable bits cleared, flags cleared (ICR).
 * - The module is not initialized (Crs_Get_Trimming() returns CRS_REQUEST_ERROR), no callback.
 */
void Ut_Crs_Deinit_RunningModule_StopsAndDisables( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;

    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Deinit() );

    TEST_ASSERT_BITS_LOW( ( UT_CRS_CR_TRIMMING | UT_CRS_IRQ_ALL ), CRS->CR );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &(crs_Trimming_t){ 0u } ) );

    UtCrs_Set_Events( CRS_ISR_SYNCOKF, 0u );
    Crs_Task();
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Deinit() of a module which is not initialized touches no register.
 *
 * \details Presets CEN and AUTOTRIMEN (trimming of another driver) and deinitializes the module.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, only the NVIC line is deactivated, CR and the clock are not touched.
 */
void Ut_Crs_Deinit_NotInitialized_DoesNotTouchRegisters( void )
{
#if defined(CRS)
    CRS->CR = UT_CRS_CR_TRIMMING;

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Deinit() );

    TEST_ASSERT_EQUAL_HEX32( UT_CRS_CR_TRIMMING, CRS->CR );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Deinit() reports error of the NVIC deactivation.
 *
 * \details Initializes the module, Nvic_Set_PeriphIrq_Inactive() returns error during Crs_Deinit().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the module is deinitialized anyway (clock disabled, trimming stopped).
 */
void Ut_Crs_Deinit_NvicError_ReturnsErrorModuleDeinitialized( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_ERROR );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Deinit() );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &(crs_Trimming_t){ 0u } ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Deinit() reports error of the CRS clock deactivation.
 *
 * \details Initializes the module, Rcc_Set_PeriphInactive() returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the module is deinitialized anyway.
 */
void Ut_Crs_Deinit_ClockError_ReturnsErrorModuleDeinitialized( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Deinit() );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &(crs_Trimming_t){ 0u } ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================ AUTOMATIC TRIMMING ========================== */

/**
 * \brief   Crs_Set_AutoTrimActive() starts the automatic trimming.
 *
 * \details Initializes the module, the HSI48 oscillator runs (RCC mock), the flags of an earlier run
 *          are preset and the trimming is started.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, CR: CEN and AUTOTRIMEN set, flags cleared by the start (ICR all clear bits).
 * - Synchronization state CRS_SYNC_TRIMMING (no synchronization event yet).
 */
void Ut_Crs_Set_AutoTrimActive_Initialized_StartsTrimming( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Default();

    CRS->ICR = 0u;

    UtCrs_Expect_Hsi48( RCC_FUNCTION_ACTIVE, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimActive() );

    TEST_ASSERT_EQUAL_HEX32( UT_CRS_CR_TRIMMING, CRS->CR & UT_CRS_CR_TRIMMING );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimActive() of a not initialized module is rejected.
 *
 * \details Starts the trimming without Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, RCC not called, CR not written.
 */
void Ut_Crs_Set_AutoTrimActive_NotInitialized_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimActive() );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimActive() requires a running HSI48 oscillator.
 *
 * \details RCC mock reports the HSI48 oscillator not ready.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, CEN and AUTOTRIMEN not set.
 */
void Ut_Crs_Set_AutoTrimActive_OscillatorNotRunning_ReturnsError( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    UtCrs_Expect_Hsi48( RCC_FUNCTION_INACTIVE, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimActive() );

    TEST_ASSERT_BITS_LOW( UT_CRS_CR_TRIMMING, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimActive() reports error of the oscillator state request.
 *
 * \details Rcc_Get_OscState() returns error (the state is reported as active).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, CEN and AUTOTRIMEN not set.
 */
void Ut_Crs_Set_AutoTrimActive_RccError_ReturnsError( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    UtCrs_Expect_Hsi48( RCC_FUNCTION_ACTIVE, RCC_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimActive() );

    TEST_ASSERT_BITS_LOW( UT_CRS_CR_TRIMMING, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimActive() of running trimming does nothing.
 *
 * \details Starts the trimming twice (the second call does not ask RCC for the oscillator).
 *
 * \par Expected results
 * - CRS_REQUEST_OK both times, no second RCC call.
 */
void Ut_Crs_Set_AutoTrimActive_AlreadyRunning_ReturnsOk( void )
{
#if defined(CRS)
    UtCrs_Init_Running();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimActive() );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimActive() verifies the start by read-back.
 *
 * \details The HW model clears CEN after every store.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the trimming is stopped (CEN, AUTOTRIMEN cleared), state CRS_SYNC_OFF.
 */
void Ut_Crs_Set_AutoTrimActive_StartNotConfirmed_ReturnsErrorStopped( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_TRIMMING;

    UtCrs_Init_Default();

    UtCrs_Expect_Hsi48( RCC_FUNCTION_ACTIVE, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_StartNotKept ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimActive() );

    TEST_ASSERT_BITS_LOW( UT_CRS_CR_TRIMMING, CRS->CR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OFF, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimInactive() stops the automatic trimming.
 *
 * \details Starts the trimming and stops it. The flags of the run are preset.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, CEN and AUTOTRIMEN cleared, flags cleared (ICR all clear bits).
 * - Synchronization state CRS_SYNC_OFF, the trim can be written again.
 */
void Ut_Crs_Set_AutoTrimInactive_Running_StopsTrimming( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_TRIMMING;

    UtCrs_Init_Running();

    CRS->ICR = 0u;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimInactive() );

    TEST_ASSERT_BITS_LOW( UT_CRS_CR_TRIMMING, CRS->CR );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OFF, syncState );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_Trimming( UT_CRS_START_TRIM ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimInactive() of a not initialized module is rejected.
 *
 * \details Stops the trimming without Crs_Init() while CEN and AUTOTRIMEN are set by another driver.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, CR not changed (the trimming of the other driver keeps running).
 */
void Ut_Crs_Set_AutoTrimInactive_NotInitialized_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    CRS->CR = UT_CRS_CR_TRIMMING;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimInactive() );

    TEST_ASSERT_EQUAL_HEX32( UT_CRS_CR_TRIMMING, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimInactive() of stopped trimming does nothing.
 *
 * \details Stops the trimming of an initialized module which was never started.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, ICR not written.
 */
void Ut_Crs_Set_AutoTrimInactive_AlreadyStopped_ReturnsOk( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    CRS->ICR = 0u;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimInactive() );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_AutoTrimInactive() verifies the stop by read-back.
 *
 * \details The HW model sets CEN after every store, the stop is not confirmed.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the module keeps the trimming state (synchronization state is not CRS_SYNC_OFF).
 */
void Ut_Crs_Set_AutoTrimInactive_StopNotConfirmed_ReturnsErrorStateKept( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_StopNotKept ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_AutoTrimInactive() );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* =============================== TRIMMING ================================= */

/**
 * \brief   Crs_Set_Trimming() writes the trim and Crs_Get_Trimming() reads it.
 *
 * \details Writes the trim 40 (trimming stopped), reads it back, then writes the limits 0 and 127.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, CR.TRIM = 40, 0 and 127, the other bits of CR are not changed.
 * - Crs_Get_Trimming() returns the written value.
 */
void Ut_Crs_Set_Trimming_Stopped_WritesTrim( void )
{
#if defined(CRS)
    crs_Trimming_t trimming = 0u;

    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_Trimming( UT_CRS_START_TRIM ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_START_TRIM, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_START_TRIM, trimming );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_Trimming( CRS_TRIMMING_MIN ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( CRS_TRIMMING_MIN, trimming );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_Trimming( UT_CRS_TRIM_MAX ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_TRIM_MAX, trimming );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_TRIM_MAX, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );

    TEST_ASSERT_BITS_LOW( ( UT_CRS_CR_TRIMMING | UT_CRS_IRQ_ALL ), CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_Trimming() rejects a trim out of the field.
 *
 * \details Writes the trim 128 into an initialized module.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the trim is not changed.
 */
void Ut_Crs_Set_Trimming_OutOfField_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( UT_CRS_TRIM_OUT_OF_FIELD ) );

    TEST_ASSERT_EQUAL_UINT32( CRS_TRIMMING_DEFAULT, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_Trimming() is rejected while the automatic trimming runs.
 *
 * \details Starts the trimming and writes the trim (the trim is controlled by the hardware).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the trim is not changed.
 */
void Ut_Crs_Set_Trimming_AutoTrimRunning_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    UtCrs_Init_Running();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( UT_CRS_START_TRIM ) );

    TEST_ASSERT_EQUAL_UINT32( CRS_TRIMMING_DEFAULT, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_Trimming() is rejected while the hardware controls the trim.
 *
 * \details Initializes the module (trimming stopped) and sets AUTOTRIMEN as another driver would,
 *          then writes the trim (the register protocol checks the bit, not only the state of the module).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, the trim is not changed.
 */
void Ut_Crs_Set_Trimming_HardwareAutoTrimSet_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    CRS->CR |= CRS_CR_AUTOTRIMEN;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( UT_CRS_START_TRIM ) );

    TEST_ASSERT_EQUAL_UINT32( CRS_TRIMMING_DEFAULT, ( CRS->CR & CRS_CR_TRIM ) >> CRS_CR_TRIM_Pos );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_Trimming() of a not initialized module is rejected.
 *
 * \details Writes the trim without Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, CR not written.
 */
void Ut_Crs_Set_Trimming_NotInitialized_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( UT_CRS_START_TRIM ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_Trimming() verifies the trim by read-back.
 *
 * \details The HW model clears the TRIM field after every store.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR.
 */
void Ut_Crs_Set_Trimming_NotKept_ReturnsError( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_TrimNotKept ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( UT_CRS_START_TRIM ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_Trimming() reads the trim adjusted by the hardware.
 *
 * \details Starts the trimming and presets the TRIM field as the hardware would adjust it.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, the preset value is returned.
 */
void Ut_Crs_Get_Trimming_AutoTrimRunning_ReturnsHardwareValue( void )
{
#if defined(CRS)
    crs_Trimming_t trimming = 0u;

    UtCrs_Init_Running();

    CRS->CR = ( CRS->CR & ~CRS_CR_TRIM ) | ( UT_CRS_START_TRIM << CRS_CR_TRIM_Pos );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_START_TRIM, trimming );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_Trimming() rejects CRS_NULL_PTR pointer and not initialized module.
 *
 * \details Calls the function without Crs_Init() and with CRS_NULL_PTR after Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, the output is not changed.
 */
void Ut_Crs_Get_Trimming_InvalidCall_ReturnsError( void )
{
#if defined(CRS)
    crs_Trimming_t trimming = UT_CRS_START_TRIM;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_START_TRIM, trimming );

    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( CRS_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================ SOFTWARE SYNC =============================== */

/**
 * \brief   Crs_Set_SoftwareSync() generates the synchronization event.
 *
 * \details Starts the trimming and requests the software event.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, CR.SWSYNC set (cleared by the hardware, in the emulation it stays set).
 */
void Ut_Crs_Set_SoftwareSync_Running_SetsSwsync( void )
{
#if defined(CRS)
    UtCrs_Init_Running();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_SoftwareSync() );

    TEST_ASSERT_BITS_HIGH( CRS_CR_SWSYNC, CRS->CR );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_CR_TRIMMING, CRS->CR & UT_CRS_CR_TRIMMING );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_SoftwareSync() is rejected while the counter is stopped.
 *
 * \details Requests the event of an initialized module with the stopped trimming and of a not
 *          initialized module.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, SWSYNC not set.
 */
void Ut_Crs_Set_SoftwareSync_NotRunning_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_SoftwareSync() );

    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_SoftwareSync() );

    TEST_ASSERT_BITS_LOW( CRS_CR_SWSYNC, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/**
 * \brief   Crs_Set_SoftwareSync() is rejected when the hardware counter is disabled.
 *
 * \details Starts the trimming, clears CEN as another driver would and requests the event (the register
 *          protocol checks the bit, not only the state of the module).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, SWSYNC not set.
 */
void Ut_Crs_Set_SoftwareSync_HardwareCounterDisabled_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    UtCrs_Init_Running();

    CRS->CR &= ~CRS_CR_CEN;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_SoftwareSync() );

    TEST_ASSERT_BITS_LOW( CRS_CR_SWSYNC, CRS->CR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================ SYNCHRONIZATION STATE ======================= */

/**
 * \brief   Crs_Get_SyncState() reports CRS_SYNC_OFF while the trimming is stopped.
 *
 * \details Reads the state of an initialized module before the start and after the stop, with the
 *          error flag preset (events are not evaluated while the trimming is stopped).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, CRS_SYNC_OFF, the flags are not acknowledged (ICR not written).
 */
void Ut_Crs_Get_SyncState_Stopped_ReturnsOff( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_ERROR;

    UtCrs_Init_Default();

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_ERRF | CRS_ISR_SYNCMISS ), 0u );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OFF, syncState );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_SyncState() rejects CRS_NULL_PTR pointer and not initialized module.
 *
 * \details Calls the function without Crs_Init() and with CRS_NULL_PTR after Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, the output is not changed.
 */
void Ut_Crs_Get_SyncState_InvalidCall_ReturnsError( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_WARNING;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );

    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_SyncState( CRS_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_SyncState() returns the stored state and has no side effect.
 *
 * \details Starts the trimming (stored state CRS_SYNC_TRIMMING) and presets the flags of all events with
 *          a large captured error (pending events, not evaluated). The registers are recorded and the
 *          function is called twice with the HW model of RegMem counting the stores to the registers.
 *
 * \par Expected results
 * - CRS_REQUEST_OK and CRS_SYNC_TRIMMING (the stored state) in both calls, the pending events are not evaluated.
 * - No register is written: ICR keeps the preset value 0, CR, CFGR and ISR are not changed, the flags stay
 *   set, no store is counted (synchronous model mode of RegMem).
 */
void Ut_Crs_Get_SyncState_PendingFlags_ReturnsStoredStateWithoutWrite( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_LARGE );

    UtCrs_Start_NoWriteCheck();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );

    syncState = CRS_SYNC_OFF;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
    TEST_ASSERT_BITS_HIGH( UT_CRS_ISR_ALL, CRS->ISR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_SyncState() returns the previous state until the pending event is evaluated.
 *
 * \details Starts the trimming and evaluates a warning event by Crs_Task(). An error event is preset
 *          (pending, not evaluated) and the state is read twice with the stores counted. Then Crs_Task()
 *          evaluates the error event and the state is read again.
 *
 * \par Expected results
 * - CRS_SYNC_WARNING after the warning event.
 * - CRS_SYNC_WARNING twice while the error event is pending, no register is written (ICR keeps the value
 *   SYNCWARNC written by the task, the error flags stay set).
 * - CRS_SYNC_ERROR after the next Crs_Task(), ICR = ERRC.
 */
void Ut_Crs_Get_SyncState_ErrorEventPending_ReturnsPreviousStateUntilTask( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCWARNF, UT_CRS_ERROR_LARGE );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCWARNC, CRS->ICR );

    UtCrs_Set_Events( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF ), 0u );

    UtCrs_Start_NoWriteCheck();

    syncState = CRS_SYNC_OFF;
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );

    syncState = CRS_SYNC_OFF;
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCWARNC, CRS->ICR );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ERRC, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* =============================== FREQUENCY ERROR ========================== */

/**
 * \brief   Crs_Get_FrequencyError() returns the captured error and its direction.
 *
 * \details Presets FECAP = 1234 with FEDIR = 1 (down-counting: the oscillator is below the target)
 *          and with FEDIR = 0.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, 1234 ticks, CRS_ERROR_DIR_DOWN and CRS_ERROR_DIR_UP.
 */
void Ut_Crs_Get_FrequencyError_ReturnsCaptureAndDirection( void )
{
#if defined(CRS)
    crs_FreqError_t freqError;

    UtCrs_Init_Default();

    CRS->ISR = ( ( UT_CRS_ERROR_LARGE << CRS_ISR_FECAP_Pos ) | CRS_ISR_FEDIR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_FrequencyError( &freqError ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_ERROR_LARGE, freqError.Ticks );
    TEST_ASSERT_EQUAL( CRS_ERROR_DIR_DOWN, freqError.Direction );

    CRS->ISR = ( UT_CRS_ERROR_LARGE << CRS_ISR_FECAP_Pos );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_FrequencyError( &freqError ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_ERROR_LARGE, freqError.Ticks );
    TEST_ASSERT_EQUAL( CRS_ERROR_DIR_UP, freqError.Direction );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_FrequencyError() rejects CRS_NULL_PTR pointer and not initialized module.
 *
 * \details Calls the function without Crs_Init() and with CRS_NULL_PTR after Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, the output is not changed.
 */
void Ut_Crs_Get_FrequencyError_InvalidCall_ReturnsError( void )
{
#if defined(CRS)
    crs_FreqError_t freqError = { UT_CRS_ERROR_LARGE, CRS_ERROR_DIR_DOWN };

    CRS->ISR = ( UT_CRS_ERROR_ONE_TICK << CRS_ISR_FECAP_Pos );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_FrequencyError( &freqError ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_ERROR_LARGE, freqError.Ticks );
    TEST_ASSERT_EQUAL( CRS_ERROR_DIR_DOWN, freqError.Direction );

    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_FrequencyError( CRS_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* =============================== ALL GETTERS ============================== */

/**
 * \brief   The getters of the module write no register and keep the flags.
 *
 * \details Starts the trimming with the interrupt configuration (all callbacks) and presets the flags of all
 *          events. Calls Crs_Get_ModuleVersion(), Crs_Get_DefaultConfig(), Crs_Get_SyncState(),
 *          Crs_Get_FrequencyError(), Crs_Get_Trimming() and Crs_Get_IrqPriority() with the HW model of RegMem
 *          counting the stores to the registers.
 *
 * \par Expected results
 * - Every getter which returns the request state returns CRS_REQUEST_OK.
 * - No register is written (no store counted, CR, CFGR, ISR and ICR keep their values, the flags stay set).
 * - No callback is called, the state is the stored one (CRS_SYNC_TRIMMING).
 */
void Ut_Crs_Getters_PendingFlags_WriteNoRegisterAndKeepFlags( void )
{
#if defined(CRS)
    crs_Config_t        config     = UtCrs_Get_IrqConfig();
    crs_Config_t        defaultCfg;
    crs_ModuleVersion_t version;
    crs_SyncState_t     syncState  = CRS_SYNC_OFF;
    crs_FreqError_t     freqError  = { 0u, CRS_ERROR_DIR_UP };
    crs_Trimming_t      trimming   = 0u;
    crs_IrqPrio_t       irqPrio    = 0u;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_LARGE );

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, CRS_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();

    UtCrs_Start_NoWriteCheck();

    version = Crs_Get_ModuleVersion();
    TEST_ASSERT_EQUAL_UINT8( UT_CRS_VERSION_MAJOR, version.Major );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_DefaultConfig( &defaultCfg ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_FrequencyError( &freqError ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_IrqPriority( &irqPrio ) );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_ERROR_LARGE, freqError.Ticks );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
    TEST_ASSERT_BITS_HIGH( UT_CRS_ISR_ALL, CRS->ISR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt + utCrs_SyncWarningCnt + utCrs_ExpectedSyncCnt + utCrs_ErrorCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ================================== TASK ================================== */

/**
 * \brief   Crs_Task() evaluates and acknowledges the events by polling.
 *
 * \details Starts the trimming, presets SYNCWARNF and calls the task, then reads the state.
 *
 * \par Expected results
 * - The flag is acknowledged by the task (ICR = SYNCWARNC), the state read afterwards is CRS_SYNC_WARNING.
 */
void Ut_Crs_Task_Running_AcknowledgesEvents( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCWARNF, UT_CRS_ERROR_LARGE );

    Crs_Task();

    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCWARNC, CRS->ICR );

    UtCrs_Set_Events( 0u, 0u );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Task() does nothing when the module is not initialized or the trimming is stopped.
 *
 * \details Presets the flags, calls the task without Crs_Init() and after Crs_Init() with the
 *          trimming stopped.
 *
 * \par Expected results
 * - ICR is not written in both cases.
 */
void Ut_Crs_Task_NotRunning_DoesNothing( void )
{
#if defined(CRS)
    UtCrs_Set_Events( ( CRS_ISR_SYNCOKF | CRS_ISR_ERRF ), 0u );

    Crs_Task();
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );

    UtCrs_Init_Default();

    CRS->ICR = 0u;
    Crs_Task();
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Task() stores the state CRS_SYNC_OK for the event with the error below the limit.
 *
 * \details Starts the trimming and presets SYNCOKF with the captured error 26 ticks (limit 27), calls the task
 *          and reads the state.
 *
 * \par Expected results
 * - CRS_SYNC_OK, the flag is acknowledged by the task (ICR = SYNCOKC only).
 */
void Ut_Crs_Task_OkEventBelowLimit_StoresStateOk( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_BELOW_LIMIT );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCOKC, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Task() stores the state CRS_SYNC_TRIMMING for the event with the error at the limit.
 *
 * \details Starts the trimming and presets SYNCOKF with the captured error 27 ticks (limit 27), calls the task
 *          and reads the state.
 *
 * \par Expected results
 * - CRS_SYNC_TRIMMING (one more trimming step is needed), the flag is acknowledged.
 */
void Ut_Crs_Task_OkEventAtLimit_StoresStateTrimming( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_AT_LIMIT );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCOKC, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Task() stores the state CRS_SYNC_WARNING, the warning has the priority over the OK event.
 *
 * \details Starts the trimming and presets SYNCWARNF together with the flag SYNCOKF of an earlier event, calls
 *          the task and reads the state.
 *
 * \par Expected results
 * - CRS_SYNC_WARNING, both flags acknowledged.
 */
void Ut_Crs_Task_WarningEvent_StoresStateWarning( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCWARNF | CRS_ISR_SYNCOKF ), UT_CRS_ERROR_LARGE );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );
    TEST_ASSERT_EQUAL_HEX32( ( CRS_ICR_SYNCWARNC | CRS_ICR_SYNCOKC ), CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Task() stores the state CRS_SYNC_ERROR for every error event.
 *
 * \details Starts the trimming. For each error flag (trimming overflow, synchronization missed,
 *          synchronization error) the state is first set to CRS_SYNC_OK by an OK event, then the error flag is
 *          preset together with the summary flag ERRF and the flags of the warning and OK events and the
 *          task is called.
 *
 * \par Expected results
 * - CRS_SYNC_OK before every error flag, CRS_SYNC_ERROR after it (the error has the highest priority),
 *   ICR = ERRC and the acknowledged flags of the other events.
 */
void Ut_Crs_Task_ErrorEvents_StoresStateError( void )
{
#if defined(CRS)
    const uint32_t errorFlags[] = { CRS_ISR_TRIMOVF, CRS_ISR_SYNCMISS, CRS_ISR_SYNCERR };

    UtCrs_Init_Running();

    for( uint32_t item = 0u; UT_CRS_COUNT( errorFlags ) > item; item++ )
    {
        crs_SyncState_t syncState = CRS_SYNC_OFF;

        UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_BELOW_LIMIT );
        Crs_Task();

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ), "Before the error flag" );
        TEST_ASSERT_EQUAL_MESSAGE( CRS_SYNC_OK, syncState, "Before the error flag" );

        CRS->ICR = 0u;
        UtCrs_Set_Events( ( errorFlags[ item ] | CRS_ISR_ERRF | CRS_ISR_SYNCWARNF | CRS_ISR_SYNCOKF ),
                          UT_CRS_ERROR_LARGE );

        Crs_Task();

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ), "Error flag" );
        TEST_ASSERT_EQUAL_MESSAGE( CRS_SYNC_ERROR, syncState, "Error flag" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( ( CRS_ICR_ERRC | CRS_ICR_SYNCWARNC | CRS_ICR_SYNCOKC ),
                                         CRS->ICR,
                                         "Error flag" );
    }
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   The stored state follows the events: the error stays until a later event shows another state.
 *
 * \details Starts the trimming, evaluates an error event by the task, then a task call without event and
 *          an OK event with the error below the limit. The state is read after every task call.
 *
 * \par Expected results
 * - CRS_SYNC_ERROR, CRS_SYNC_ERROR (no event, the state is kept), CRS_SYNC_OK.
 */
void Ut_Crs_Task_ErrorThenEvents_StateFollowsEvents( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    UtCrs_Set_Events( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF ), 0u );
    Crs_Task();
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );

    UtCrs_Set_Events( 0u, 0u );
    Crs_Task();
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );

    UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_BELOW_LIMIT );
    Crs_Task();
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   The expected synchronization flag does not change the state and is acknowledged by the task.
 *
 * \details Starts the trimming and presets ESYNCF only.
 *
 * \par Expected results
 * - CRS_SYNC_TRIMMING (the state of the start), ICR = ESYNCC.
 */
void Ut_Crs_Task_ExpectedSyncEvent_StateKeptFlagAcknowledged( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_ESYNCF, 0u );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ESYNCC, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Task() does not acknowledge the flags served by the interrupt.
 *
 * \details Initializes the module with the OK callback only (the interrupt of the OK event is enabled), starts
 *          the trimming, presets SYNCOKF together with ESYNCF and calls the task.
 *
 * \par Expected results
 * - CRS_SYNC_OK (the state is evaluated), ICR = ESYNCC only (the OK flag is left to the interrupt).
 * - The OK callback is not called by the task.
 */
void Ut_Crs_Task_InterruptEnabledFlag_LeftToInterrupt( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_Config();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    config.SyncOkIsr   = UtCrs_SyncOkCallback;
    config.IrqPriority = UT_CRS_IRQ_PRIO;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCOKF | CRS_ISR_ESYNCF ), UT_CRS_ERROR_BELOW_LIMIT );

    Crs_Task();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ESYNCC, CRS->ICR );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================== EVENTS CLEAR ============================== */

/**
 * \brief   Crs_Set_EventsClear() evaluates the pending event and acknowledges it, for every event.
 *
 * \details Starts the trimming. For each event (synchronization OK, warning, expected synchronization, trimming
 *          limit, synchronization missed, synchronization out of range) the stored state is first set to
 *          CRS_SYNC_TRIMMING (OK event at the limit evaluated by the task), then the flags of the event are
 *          preset and the event is selected for the acknowledgement.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, the state is CRS_SYNC_OK, CRS_SYNC_WARNING, CRS_SYNC_TRIMMING (the expected synchronization
 *   does not change it), CRS_SYNC_ERROR for the three error events.
 * - ICR holds the clear bit of the event only (SYNCOKC, SYNCWARNC, ESYNCC, ERRC for the error events).
 */
void Ut_Crs_Set_EventsClear_EachEvent_EvaluatedAndAcknowledged( void )
{
#if defined(CRS)
    const utCrs_EventItem_t items[] =
    {
        { CRS_EVENT_SYNC_OK,           CRS_ISR_SYNCOKF,                     UT_CRS_ERROR_BELOW_LIMIT,
          CRS_ICR_SYNCOKC,             CRS_SYNC_OK       },
        { CRS_EVENT_SYNC_WARNING,      CRS_ISR_SYNCWARNF,                   UT_CRS_ERROR_LARGE,
          CRS_ICR_SYNCWARNC,           CRS_SYNC_WARNING  },
        { CRS_EVENT_EXPECTED_SYNC,     CRS_ISR_ESYNCF,                      0u,
          CRS_ICR_ESYNCC,              CRS_SYNC_TRIMMING },
        { CRS_EVENT_TRIM_LIMIT,        ( CRS_ISR_TRIMOVF  | CRS_ISR_ERRF ), 0u,
          CRS_ICR_ERRC,                CRS_SYNC_ERROR    },
        { CRS_EVENT_SYNC_MISSED,       ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF ), 0u,
          CRS_ICR_ERRC,                CRS_SYNC_ERROR    },
        { CRS_EVENT_SYNC_OUT_OF_RANGE, ( CRS_ISR_SYNCERR  | CRS_ISR_ERRF ), 0u,
          CRS_ICR_ERRC,                CRS_SYNC_ERROR    },
    };

    UtCrs_Init_Running();

    for( uint32_t item = 0u; UT_CRS_COUNT( items ) > item; item++ )
    {
        crs_SyncState_t syncState = CRS_SYNC_OFF;

        UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_AT_LIMIT );
        Crs_Task();

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ), "Before the event" );
        TEST_ASSERT_EQUAL_MESSAGE( CRS_SYNC_TRIMMING, syncState, "Before the event" );

        CRS->ICR = 0u;
        UtCrs_Set_Events( items[ item ].IsrFlags, items[ item ].ErrorTicks );

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Set_EventsClear( items[ item ].Event ), "Event" );

        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ), "Event" );
        TEST_ASSERT_EQUAL_MESSAGE( items[ item ].State, syncState, "Event" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( items[ item ].IcrValue, CRS->ICR, "Event" );
    }
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() with all events acknowledges all flags.
 *
 * \details Starts the trimming, presets the flags of all events and selects CRS_EVENT_ALL.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, ICR holds all clear bits, state CRS_SYNC_ERROR (the error has the highest priority).
 */
void Ut_Crs_Set_EventsClear_AllEvents_AcknowledgesAllFlags( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_LARGE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() evaluates the events which are not selected and leaves their flags.
 *
 * \details Starts the trimming, presets SYNCOKF with the captured error 10 ticks together with ESYNCF and
 *          selects the expected synchronization only.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, the state is CRS_SYNC_OK (the OK event is evaluated, no event is lost).
 * - ICR = ESYNCC only (the OK flag is not acknowledged, it stays set in ISR).
 */
void Ut_Crs_Set_EventsClear_UnselectedEventPending_StateEvaluatedFlagKept( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCOKF | CRS_ISR_ESYNCF ), UT_CRS_ERROR_SMALL );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_EXPECTED_SYNC ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ESYNCC, CRS->ICR );
    TEST_ASSERT_BITS_HIGH( CRS_ISR_SYNCOKF, CRS->ISR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() stores the error state when the error event is not selected.
 *
 * \details Starts the trimming, presets SYNCMISS with the summary flag ERRF and SYNCOKF and selects the OK
 *          event only.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, the state is CRS_SYNC_ERROR (the pending error is evaluated, not lost).
 * - ICR = SYNCOKC only (the error flags are not acknowledged, they stay set in ISR).
 */
void Ut_Crs_Set_EventsClear_ErrorEventNotSelected_StateErrorFlagKept( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF | CRS_ISR_SYNCOKF ), UT_CRS_ERROR_SMALL );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_SYNC_OK ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCOKC, CRS->ICR );
    TEST_ASSERT_BITS_HIGH( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF ), CRS->ISR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   The error events share one acknowledge bit.
 *
 * \details Starts the trimming and presets the three error flags with ERRF. One of them (synchronization
 *          missed) is selected. Then only SYNCMISS is pending and another error event (trimming limit,
 *          not pending) is selected.
 *
 * \par Expected results
 * - First call: CRS_REQUEST_OK, ICR = ERRC (the acknowledge bit clears all error flags), state CRS_SYNC_ERROR.
 * - Second call: CRS_REQUEST_OK, ICR not written (no selected event is pending), state CRS_SYNC_ERROR.
 */
void Ut_Crs_Set_EventsClear_ErrorEvents_ShareAcknowledgeBit( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( UT_CRS_ISR_ERRORS | CRS_ISR_ERRF ), 0u );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_SYNC_MISSED ) );

    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ERRC, CRS->ICR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF ), 0u );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_TRIM_LIMIT ) );

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() with the empty mask evaluates the events and acknowledges none.
 *
 * \details Starts the trimming, presets SYNCWARNF and selects CRS_EVENT_NONE with the stores counted.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, the state is CRS_SYNC_WARNING (the event is evaluated).
 * - No register is written (ICR not written, the flag stays set).
 */
void Ut_Crs_Set_EventsClear_EmptyMask_EvaluatesWithoutWrite( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCWARNF, UT_CRS_ERROR_LARGE );

    UtCrs_Start_NoWriteCheck();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_NONE ) );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() writes nothing when no flag is pending.
 *
 * \details Starts the trimming, no flag is set and all events are selected with the stores counted.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, no register is written, the state stays CRS_SYNC_TRIMMING.
 */
void Ut_Crs_Set_EventsClear_SelectedEventNotPending_WritesNothing( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( 0u, 0u );

    UtCrs_Start_NoWriteCheck();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() acknowledges the events of the enabled interrupts without a callback.
 *
 * \details Initializes the module with all callbacks, starts the trimming, presets the flags of all events and
 *          selects CRS_EVENT_ALL. The hardware clears the flags (the preset of the status register is
 *          removed) and the captured ISR is called.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, ICR holds all clear bits, state CRS_SYNC_ERROR, no callback called.
 * - The ISR called afterwards finds no flag and calls no callback.
 */
void Ut_Crs_Set_EventsClear_InterruptEvents_AcknowledgedWithoutCallback( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_IrqConfig();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_SMALL );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt + utCrs_SyncWarningCnt + utCrs_ExpectedSyncCnt + utCrs_ErrorCnt );

    UtCrs_Set_Events( 0u, 0u );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt + utCrs_SyncWarningCnt + utCrs_ExpectedSyncCnt + utCrs_ErrorCnt );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() is accepted while the trimming is stopped, the state stays CRS_SYNC_OFF.
 *
 * \details Initializes the module (trimming stopped), presets SYNCMISS with ERRF and SYNCOKF and selects
 *          CRS_EVENT_ALL. The function is not refused, because nothing in the module requires it: the
 *          interrupt handler acknowledges the flags of a stopped trimming in the same way.
 *
 * \par Expected results
 * - CRS_REQUEST_OK, the pending flags are acknowledged (ICR = ERRC and SYNCOKC).
 * - The state stays CRS_SYNC_OFF (the events are not evaluated while the trimming is stopped).
 */
void Ut_Crs_Set_EventsClear_TrimmingStopped_ReturnsOkStateOff( void )
{
#if defined(CRS)
    crs_SyncState_t syncState = CRS_SYNC_ERROR;

    UtCrs_Init_Default();

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF | CRS_ISR_SYNCOKF ), UT_CRS_ERROR_SMALL );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    TEST_ASSERT_EQUAL_HEX32( ( CRS_ICR_ERRC | CRS_ICR_SYNCOKC ), CRS->ICR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OFF, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() rejects a mask with an item which is not an event.
 *
 * \details Starts the trimming and presets the flags of all events. Selects the masks 0x40 (the first bit above
 *          the events), CRS_EVENT_ALL with that bit, the bit 31 and 0xFFFFFFFF with the stores counted.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, no register is written (ICR not written).
 * - The pending events are not evaluated (the stored state stays CRS_SYNC_TRIMMING).
 */
void Ut_Crs_Set_EventsClear_InvalidMask_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    const crs_EventMask_t invalidMasks[] =
    {
        UT_CRS_EVENT_ABOVE_ALL,
        ( (crs_EventMask_t)CRS_EVENT_ALL | UT_CRS_EVENT_ABOVE_ALL ),
        UT_CRS_EVENT_BIT_31,
        UINT32_MAX,
    };
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_Running();

    CRS->ICR = 0u;
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_LARGE );

    UtCrs_Start_NoWriteCheck();

    for( uint32_t item = 0u; UT_CRS_COUNT( invalidMasks ) > item; item++ )
    {
        TEST_ASSERT_EQUAL_MESSAGE( CRS_REQUEST_ERROR, Crs_Set_EventsClear( invalidMasks[ item ] ), "Mask" );
    }

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_EventsClear() of a module which is not initialized is rejected.
 *
 * \details Presets the flags of all events and calls the function before Crs_Init() and after Crs_Deinit()
 *          with the stores counted.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR both times, no register is written (ICR not written).
 */
void Ut_Crs_Set_EventsClear_NotInitialized_ReturnsErrorWithoutWrite( void )
{
#if defined(CRS)
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_LARGE );

    UtCrs_Start_NoWriteCheck();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    UtCrs_Assert_NoWrite();

    UtCrs_Init_Running();
    UtCrs_Expect_Deinit();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Deinit() );

    CRS->ICR = 0u;
    UtCrs_Set_Events( UT_CRS_ISR_ALL, UT_CRS_ERROR_LARGE );

    UtCrs_Start_NoWriteCheck();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* =============================== INTERRUPT ================================ */

/**
 * \brief   ISR calls the callback of the OK event and acknowledges the flag.
 *
 * \details Initializes the module with all callbacks, starts the trimming, presets SYNCOKF with the
 *          captured error 10 ticks and calls the captured ISR.
 *
 * \par Expected results
 * - OK callback called once, no other callback, ICR = SYNCOKC, state CRS_SYNC_OK.
 */
void Ut_Crs_Isr_OkEvent_CallsCallbackAndAcknowledges( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_IrqConfig();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_SMALL );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_SyncOkCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncWarningCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_ExpectedSyncCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCOKC, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR calls the callback of the warning event and acknowledges the flag.
 *
 * \details Initializes the module with all callbacks, starts the trimming, presets SYNCWARNF and calls the ISR.
 *
 * \par Expected results
 * - Warning callback called once, no other callback, ICR = SYNCWARNC, state CRS_SYNC_WARNING.
 */
void Ut_Crs_Isr_WarningEvent_CallsCallbackAndAcknowledges( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_IrqConfig();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCWARNF, UT_CRS_ERROR_LARGE );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_SyncWarningCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCWARNC, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR calls the callback of the expected synchronization and acknowledges the flag.
 *
 * \details Initializes the module with all callbacks, starts the trimming, presets ESYNCF and calls the ISR.
 *
 * \par Expected results
 * - Expected synchronization callback called once, no other callback, ICR = ESYNCC.
 */
void Ut_Crs_Isr_ExpectedSyncEvent_CallsCallbackAndAcknowledges( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_ESYNCF, 0u );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_ExpectedSyncCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncWarningCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ESYNCC, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR reports the error events in the mask of the error callback.
 *
 * \details Initializes the module with all callbacks, starts the trimming and calls the ISR with each
 *          error flag preset alone and all of them together (with the summary flag ERRF).
 *
 * \par Expected results
 * - Error callback called with the mask CRS_ERROR_TRIM_LIMIT, CRS_ERROR_SYNC_MISSED,
 *   CRS_ERROR_SYNC_OUT_OF_RANGE and CRS_ERROR_ALL, ICR = ERRC, state CRS_SYNC_ERROR.
 */
void Ut_Crs_Isr_ErrorEvents_CallsCallbackWithErrorMask( void )
{
#if defined(CRS)
    const uint32_t     errorFlags[] = { CRS_ISR_TRIMOVF, CRS_ISR_SYNCMISS, CRS_ISR_SYNCERR, UT_CRS_ISR_ERRORS };
    const crs_Error_t  errorMasks[] = { CRS_ERROR_TRIM_LIMIT, CRS_ERROR_SYNC_MISSED, CRS_ERROR_SYNC_OUT_OF_RANGE,
                                        CRS_ERROR_ALL };
    crs_Config_t       config           = UtCrs_Get_IrqConfig();
    crs_SyncState_t    syncState        = CRS_SYNC_OFF;

    UtCrs_Init_IrqRunning( &config );

    for( uint32_t item = 0u; UT_CRS_COUNT( errorMasks ) > item; item++ )
    {
        CRS->ICR = 0u;
        UtCrs_Set_Events( ( errorFlags[ item ] | CRS_ISR_ERRF ), 0u );

        utCrs_Isr();

        TEST_ASSERT_EQUAL_UINT32_MESSAGE( item + 1u, utCrs_ErrorCnt, "Error flag" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( errorMasks[ item ], utCrs_LastError, "Error flag" );
        TEST_ASSERT_EQUAL_HEX32_MESSAGE( CRS_ICR_ERRC, CRS->ICR, "Error flag" );
    }

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR calls the callbacks of all signaled events.
 *
 * \details Initializes the module with all callbacks, starts the trimming, presets the flags of all
 *          events at once and calls the ISR.
 *
 * \par Expected results
 * - Every callback called once, all flags acknowledged (ICR all clear bits), state CRS_SYNC_ERROR.
 */
void Ut_Crs_Isr_AllEvents_CallsAllCallbacks( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_IrqConfig();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCOKF | CRS_ISR_SYNCWARNF | CRS_ISR_ESYNCF | CRS_ISR_ERRF | CRS_ISR_SYNCMISS ), 0u );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_SyncOkCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_SyncWarningCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_ExpectedSyncCnt );
    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( UT_CRS_ICR_ALL, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR acknowledges the flags of the events without callback.
 *
 * \details Initializes the module with the error callback only, starts the trimming, presets SYNCOKF
 *          and ESYNCF (no interrupt of them is enabled) together with the error flag and calls the ISR.
 *
 * \par Expected results
 * - Error callback called once, no crash on the missing callbacks, ICR acknowledges all flags
 *   (SYNCOKC, ESYNCC, ERRC).
 */
void Ut_Crs_Isr_EventWithoutCallback_FlagAcknowledged( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_Config();

    config.ErrorIsr    = UtCrs_ErrorCallback;
    config.IrqPriority = UT_CRS_IRQ_PRIO;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCOKF | CRS_ISR_ESYNCF | CRS_ISR_ERRF | CRS_ISR_SYNCERR ), 0u );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_ErrorCnt );
    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt );
    TEST_ASSERT_EQUAL_HEX32( ( CRS_ICR_SYNCOKC | CRS_ICR_ESYNCC | CRS_ICR_ERRC ), CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR without flags does nothing.
 *
 * \details Initializes the module with all callbacks, starts the trimming and calls the ISR without flags.
 *
 * \par Expected results
 * - No callback called, ICR not written.
 */
void Ut_Crs_Isr_NoFlag_DoesNotCallCallbacks( void )
{
#if defined(CRS)
    crs_Config_t config = UtCrs_Get_IrqConfig();

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncOkCnt + utCrs_SyncWarningCnt + utCrs_ExpectedSyncCnt + utCrs_ErrorCnt );
    TEST_ASSERT_EQUAL_HEX32( 0u, CRS->ICR );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   ISR after the stop of the trimming does not change the state.
 *
 * \details Initializes the module with all callbacks, starts and stops the trimming, then presets an
 *          error flag (late interrupt) and calls the ISR.
 *
 * \par Expected results
 * - The flag is acknowledged, the state stays CRS_SYNC_OFF.
 */
void Ut_Crs_Isr_AfterStop_StateStaysOff( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_IrqConfig();
    crs_SyncState_t syncState = CRS_SYNC_ERROR;

    UtCrs_Init_IrqRunning( &config );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimInactive() );

    CRS->ICR = 0u;
    UtCrs_Set_Events( ( CRS_ISR_SYNCMISS | CRS_ISR_ERRF ), 0u );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_ERRC, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OFF, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   The state stored by the ISR is returned by the getter until the next evaluation.
 *
 * \details Initializes the module with all callbacks, starts the trimming, presets SYNCOKF with the captured
 *          error 10 ticks and calls the captured ISR. Then SYNCWARNF is preset (pending, the ISR did not run yet),
 *          the state is read twice with the stores counted, and the ISR is called again.
 *
 * \par Expected results
 * - First ISR: OK callback called once, ICR = SYNCOKC, state CRS_SYNC_OK (the interrupt path is not changed).
 * - Getter while the warning is pending: CRS_SYNC_OK twice, no register written, the warning callback is not called.
 * - Second ISR: warning callback called once, ICR = SYNCWARNC, state CRS_SYNC_WARNING.
 */
void Ut_Crs_Isr_StoredState_ReturnedByGetterUntilNextEvaluation( void )
{
#if defined(CRS)
    crs_Config_t    config    = UtCrs_Get_IrqConfig();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    UtCrs_Init_IrqRunning( &config );

    CRS->ICR = 0u;
    UtCrs_Set_Events( CRS_ISR_SYNCOKF, UT_CRS_ERROR_SMALL );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_SyncOkCnt );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCOKC, CRS->ICR );

    UtCrs_Set_Events( CRS_ISR_SYNCWARNF, UT_CRS_ERROR_LARGE );

    UtCrs_Start_NoWriteCheck();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );

    syncState = CRS_SYNC_OFF;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );

    UtCrs_Assert_NoWrite();

    TEST_ASSERT_EQUAL_UINT32( 0u, utCrs_SyncWarningCnt );

    utCrs_Isr();

    TEST_ASSERT_EQUAL_UINT32( 1u, utCrs_SyncWarningCnt );
    TEST_ASSERT_EQUAL_HEX32( CRS_ICR_SYNCWARNC, CRS->ICR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_WARNING, syncState );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* ============================ INTERRUPT PRIORITY ========================== */

/**
 * \brief   Crs_Set_IrqPriority() sets the priority in the NVIC module.
 *
 * \details Sets the priority of an initialized module, NVIC mock accepts and refuses it.
 *
 * \par Expected results
 * - CRS_REQUEST_OK and CRS_REQUEST_ERROR (error of NVIC).
 */
void Ut_Crs_Set_IrqPriority_Initialized_CallsNvic( void )
{
#if defined(CRS)
    UtCrs_Init_Default();

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, UT_CRS_IRQ_PRIO, NVIC_REQUEST_OK );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_IrqPriority( UT_CRS_IRQ_PRIO ) );

    Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, UT_CRS_IRQ_PRIO, NVIC_REQUEST_ERROR );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_IrqPriority( UT_CRS_IRQ_PRIO ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Set_IrqPriority() of a not initialized module is rejected.
 *
 * \details Sets the priority without Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR, NVIC not called.
 */
void Ut_Crs_Set_IrqPriority_NotInitialized_ReturnsError( void )
{
#if defined(CRS)
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_IrqPriority( UT_CRS_IRQ_PRIO ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_IrqPriority() reads the priority from the NVIC module.
 *
 * \details Reads the priority of an initialized module (NVIC mock returns 3), then with NVIC error.
 *
 * \par Expected results
 * - CRS_REQUEST_OK and priority 3, then CRS_REQUEST_ERROR.
 */
void Ut_Crs_Get_IrqPriority_Initialized_ReadsFromNvic( void )
{
#if defined(CRS)
    crs_IrqPrio_t irqPrio = 0u;

    UtCrs_Init_Default();

    utCrs_NvicPrio = UT_CRS_IRQ_PRIO;

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, CRS_NULL_PTR, NVIC_REQUEST_OK );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();
    Nvic_Get_PeriphIrq_Prio_ReturnThruPtr_irqPrio( &utCrs_NvicPrio );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_IrqPriority( &irqPrio ) );
    TEST_ASSERT_EQUAL_UINT32( UT_CRS_IRQ_PRIO, irqPrio );

    Nvic_Get_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, CRS_NULL_PTR, NVIC_REQUEST_ERROR );
    Nvic_Get_PeriphIrq_Prio_IgnoreArg_irqPrio();
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_IrqPriority( &irqPrio ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_Get_IrqPriority() rejects CRS_NULL_PTR pointer and not initialized module.
 *
 * \details Calls the function without Crs_Init() and with CRS_NULL_PTR after Crs_Init().
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in both cases, NVIC not called.
 */
void Ut_Crs_Get_IrqPriority_InvalidCall_ReturnsError( void )
{
#if defined(CRS)
    crs_IrqPrio_t irqPrio = 0u;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_IrqPriority( &irqPrio ) );

    UtCrs_Init_Default();

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_IrqPriority( CRS_NULL_PTR ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* =================================== PINS ================================= */

/**
 * \brief   Crs_InitSyncGpio() configures the CRS_SYNC pin PA8.
 *
 * \details Initializes the pin PA8 (does not depend on the state of the module).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, Gpio_Init() called once for the port A, pin 8, alternate function mode,
 *   alternate function 4, no pull, push-pull, low speed.
 */
void Ut_Crs_InitSyncGpio_PinPa8_ConfiguresAlternateFunction( void )
{
#if defined(CRS)
    gpio_Config_t expected = { 0u };

    expected.PortId         = GPIO_PORT_A;
    expected.PinId          = GPIO_PIN_ID_8;
    expected.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_LOW;
    expected.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected.PinAltFunction = GPIO_ALT_FUNC_4;

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_InitSyncGpio( CRS_SYNC_PIN_PA8 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_InitSyncGpio() configures the CRS_SYNC pin PF0.
 *
 * \details Initializes the pin PF0 (shared with OSC_IN, does not depend on the state of the module).
 *
 * \par Expected results
 * - CRS_REQUEST_OK, Gpio_Init() called once for the port F, pin 0, alternate function mode,
 *   alternate function 0, no pull, push-pull, low speed.
 */
void Ut_Crs_InitSyncGpio_PinPf0_ConfiguresAlternateFunction( void )
{
#if defined(CRS)
    gpio_Config_t expected = { 0u };

    expected.PortId         = GPIO_PORT_F;
    expected.PinId          = GPIO_PIN_ID_0;
    expected.PinMode        = GPIO_PIN_MODE_ALTERNATE;
    expected.PinPull        = GPIO_PIN_PULL_NONE;
    expected.PinSpeed       = GPIO_PIN_SPEED_LOW;
    expected.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
    expected.PinAltFunction = GPIO_ALT_FUNC_0;

    Gpio_Init_ExpectAndReturn( &expected, GPIO_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_InitSyncGpio( CRS_SYNC_PIN_PF0 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_InitSyncGpio() reports error of the GPIO module.
 *
 * \details Gpio_Init() returns error.
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR.
 */
void Ut_Crs_InitSyncGpio_GpioError_ReturnsError( void )
{
#if defined(CRS)
    Gpio_Init_ExpectAnyArgsAndReturn( GPIO_REQUEST_ERROR );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_InitSyncGpio( CRS_SYNC_PIN_PA8 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}


/**
 * \brief   Crs_InitSyncGpio() rejects the unused pin and an item which is not in the list.
 *
 * \details Initializes CRS_SYNC_PIN_UNUSED, the pin PA8 with a wrong alternate function (0) and the pin
 *          PB3 of the other families (alternate function 10).
 *
 * \par Expected results
 * - CRS_REQUEST_ERROR in all cases, GPIO module not called.
 */
void Ut_Crs_InitSyncGpio_InvalidPin_ReturnsErrorWithoutAccess( void )
{
#if defined(CRS)
    const crs_SyncPin_t pinPa8Af0 = (crs_SyncPin_t)CRS_PIN_BIT_MASK_ENCODE( GPIO_PORT_A,
                                                                            GPIO_PIN_ID_8,
                                                                            GPIO_ALT_FUNC_0 );
    const crs_SyncPin_t pinPb3    = (crs_SyncPin_t)CRS_PIN_BIT_MASK_ENCODE( GPIO_PORT_B,
                                                                            GPIO_PIN_ID_3,
                                                                            GPIO_ALT_FUNC_10 );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_InitSyncGpio( CRS_SYNC_PIN_UNUSED ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_InitSyncGpio( pinPa8Af0 ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_InitSyncGpio( pinPb3 ) );
#else
    TEST_IGNORE_MESSAGE( UT_CRS_NO_CRS_MSG );
#endif /* CRS */
}

/* =========================== LOCAL FUNCTIONS ============================== */

#if defined(CRS)
/** Stub of Nvic_Set_PeriphIrq_Handler - stores registered CRS ISR */
static nvic_RequestState_t UtCrs_NvicSetHandlerStub( nvic_PeriphIrqList_t irqId,
                                                     const nvic_IsrCallback_t irqHandler,
                                                     int callCnt )
{
    (void)callCnt;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_RCC_CRS, irqId );

    utCrs_Isr = irqHandler;

    return ( NVIC_REQUEST_OK );
}


/** Stub of Nvic_Set_PeriphIrq_Handler - refuses the handler */
static nvic_RequestState_t UtCrs_NvicSetHandlerErrorStub( nvic_PeriphIrqList_t irqId,
                                                          const nvic_IsrCallback_t irqHandler,
                                                          int callCnt )
{
    (void)callCnt;
    (void)irqHandler;

    TEST_ASSERT_EQUAL( NVIC_PERIPH_IRQ_RCC_CRS, irqId );

    return ( NVIC_REQUEST_ERROR );
}


/** Expected synchronization callback - counts calls */
static void UtCrs_ExpectedSyncCallback( void )
{
    utCrs_ExpectedSyncCnt++;
}


/** Synchronization OK callback - counts calls */
static void UtCrs_SyncOkCallback( void )
{
    utCrs_SyncOkCnt++;
}


/** Synchronization warning callback - counts calls */
static void UtCrs_SyncWarningCallback( void )
{
    utCrs_SyncWarningCnt++;
}


/** Synchronization error callback - counts calls and stores the error mask */
static void UtCrs_ErrorCallback( crs_Error_t errorMask )
{
    utCrs_ErrorCnt++;
    utCrs_LastError = errorMask;
}


/** Returns the default configuration */
static crs_Config_t UtCrs_Get_Config( void )
{
    crs_Config_t config;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_DefaultConfig( &config ) );

    return ( config );
}


/** Returns the default configuration with all callbacks and the interrupt priority */
static crs_Config_t UtCrs_Get_IrqConfig( void )
{
    crs_Config_t config = UtCrs_Get_Config();

    config.ExpectedSyncIsr = UtCrs_ExpectedSyncCallback;
    config.SyncOkIsr       = UtCrs_SyncOkCallback;
    config.SyncWarningIsr  = UtCrs_SyncWarningCallback;
    config.ErrorIsr        = UtCrs_ErrorCallback;
    config.IrqPriority     = UT_CRS_IRQ_PRIO;

    return ( config );
}


/** Returns the expected value of CFGR (source, divider and polarity bits already positioned) */
static uint32_t UtCrs_Get_Cfgr( uint32_t srcDivPol, uint32_t errorLimit, uint32_t reload )
{
    return ( srcDivPol | ( errorLimit << CRS_CFGR_FELIM_Pos ) | reload );
}


/** Expects the calls of a successful Crs_Init() (clock, NVIC deactivation, interrupt configuration) */
static void UtCrs_Expect_Init( crs_FunctionState_t irqState )
{
    Rcc_Set_PeriphActive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );

    if( CRS_FUNCTION_ACTIVE == irqState )
    {
        Nvic_Set_PeriphIrq_Prio_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, UT_CRS_IRQ_PRIO, NVIC_REQUEST_OK );
        Nvic_Set_PeriphIrq_Active_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    }
    else
    {
        /* Interrupt is not used */
    }
}


/** Expects the calls of Crs_Deinit() of an initialized module (NVIC deactivation, clock disabled) */
static void UtCrs_Expect_Deinit( void )
{
    Nvic_Set_PeriphIrq_Inactive_ExpectAndReturn( NVIC_PERIPH_IRQ_RCC_CRS, NVIC_REQUEST_OK );
    Rcc_Set_PeriphInactive_ExpectAndReturn( RCC_PERIPH_CRS, RCC_REQUEST_OK );
}


/** Expects the calls of Crs_Init() which fails after the registers were touched (the module is deinitialized) */
static void UtCrs_Expect_InitFailure( void )
{
    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );
    UtCrs_Expect_Deinit();
}


/** Expects the request of the HSI48 oscillator state */
static void UtCrs_Expect_Hsi48( rcc_FunctionState_t oscState, rcc_RequestState_t reqState )
{
    utCrs_OscState = oscState;

    Rcc_Get_OscState_ExpectAndReturn( RCC_OSC_HSIUSB48, CRS_NULL_PTR, reqState );
    Rcc_Get_OscState_IgnoreArg_retState();
    Rcc_Get_OscState_ReturnThruPtr_retState( &utCrs_OscState );
}


/** Initializes the module with the default configuration (trimming stopped) */
static void UtCrs_Init_Default( void )
{
    crs_Config_t config = UtCrs_Get_Config();

    UtCrs_Expect_Init( CRS_FUNCTION_INACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
}


/** Initializes the module with the configuration which uses the interrupt (trimming stopped) */
static void UtCrs_Init_Irq( const crs_Config_t * const config )
{
    UtCrs_Expect_Init( CRS_FUNCTION_ACTIVE );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( config ) );
}


/** Initializes the module with the default configuration and starts the trimming */
static void UtCrs_Init_Running( void )
{
    UtCrs_Init_Default();
    UtCrs_Start();
}


/** Initializes the module with the configuration which uses the interrupt and starts the trimming */
static void UtCrs_Init_IrqRunning( const crs_Config_t * const config )
{
    UtCrs_Init_Irq( config );
    UtCrs_Start();
}


/** Starts the trimming of the initialized module (the HSI48 oscillator runs) */
static void UtCrs_Start( void )
{
    UtCrs_Expect_Hsi48( RCC_FUNCTION_ACTIVE, RCC_REQUEST_OK );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimActive() );
}


/** Presets the status register: the flags and the captured error (counting up) */
static void UtCrs_Set_Events( uint32_t isrFlags, uint32_t errorTicks )
{
    CRS->ISR = ( isrFlags | ( errorTicks << CRS_ISR_FECAP_Pos ) );
}


/** HW model: the reload field of CFGR stays zero (written configuration does not stay) */
static void UtCrs_HwModel_ReloadNotKept( void )
{
    (void)__atomic_and_fetch( &CRS->CFGR, (uint32_t)~CRS_CFGR_RELOAD, __ATOMIC_SEQ_CST );
}


/** HW model: the TRIM field of CR stays zero (written trim does not stay) */
static void UtCrs_HwModel_TrimNotKept( void )
{
    (void)__atomic_and_fetch( &CRS->CR, (uint32_t)~CRS_CR_TRIM, __ATOMIC_SEQ_CST );
}


/** HW model: the error interrupt enable bit of CR stays zero */
static void UtCrs_HwModel_IrqEnableNotKept( void )
{
    (void)__atomic_and_fetch( &CRS->CR, (uint32_t)~CRS_CR_ERRIE, __ATOMIC_SEQ_CST );
}


/** HW model: the frequency error counter enable bit of CR stays zero (start not confirmed) */
static void UtCrs_HwModel_StartNotKept( void )
{
    (void)__atomic_and_fetch( &CRS->CR, (uint32_t)~CRS_CR_CEN, __ATOMIC_SEQ_CST );
}


/** HW model: the frequency error counter enable bit of CR stays set (stop not confirmed) */
static void UtCrs_HwModel_StopNotKept( void )
{
    (void)__atomic_or_fetch( &CRS->CR, (uint32_t)CRS_CR_CEN, __ATOMIC_SEQ_CST );
}


/** HW model: counts the stores to the registers (the model is called after every store) */
static void UtCrs_HwModel_CountStores( void )
{
    (void)__atomic_add_fetch( &utCrs_StoreCnt, 1u, __ATOMIC_SEQ_CST );
}


/** Records the registers and starts the counting of the stores, the check is UtCrs_Assert_NoWrite() */
static void UtCrs_Start_NoWriteCheck( void )
{
    utCrs_RegsBefore.Cr   = CRS->CR;
    utCrs_RegsBefore.Cfgr = CRS->CFGR;
    utCrs_RegsBefore.Isr  = CRS->ISR;
    utCrs_RegsBefore.Icr  = CRS->ICR;

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelActive( UtCrs_HwModel_CountStores ) );

    __atomic_store_n( &utCrs_StoreCnt, 0u, __ATOMIC_SEQ_CST );
}


/**
 * Stops the counting and checks that no register was written since UtCrs_Start_NoWriteCheck(): no store was
 * counted (synchronous model mode of RegMem only, in the thread mode the model is called repeatedly) and
 * the registers keep the recorded values.
 */
static void UtCrs_Assert_NoWrite( void )
{
    const regMem_ModelMode_t modelMode = RegMem_Get_ModelMode();
    const uint32_t           storeCnt  = __atomic_load_n( &utCrs_StoreCnt, __ATOMIC_SEQ_CST );

    TEST_ASSERT_EQUAL( REGMEM_REQUEST_OK, RegMem_Set_ModelInactive() );

    if( REGMEM_MODEL_MODE_SYNC == modelMode )
    {
        TEST_ASSERT_EQUAL_UINT32_MESSAGE( 0u, storeCnt, "Store to a register" );
    }
    else
    {
        /* The model runs in a thread, the stores are not counted, the values are checked only */
    }

    TEST_ASSERT_EQUAL_HEX32_MESSAGE( utCrs_RegsBefore.Cr,   CRS->CR,   "CR changed" );
    TEST_ASSERT_EQUAL_HEX32_MESSAGE( utCrs_RegsBefore.Cfgr, CRS->CFGR, "CFGR changed" );
    TEST_ASSERT_EQUAL_HEX32_MESSAGE( utCrs_RegsBefore.Isr,  CRS->ISR,  "ISR changed" );
    TEST_ASSERT_EQUAL_HEX32_MESSAGE( utCrs_RegsBefore.Icr,  CRS->ICR,  "ICR changed" );
}
#endif /* CRS */
