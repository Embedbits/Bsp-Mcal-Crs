/**
 * \author Mr.Nobody
 * \file ItTest_Crs.c
 * \ingroup Crs
 * \brief Integration tests of Clock Recovery System (CRS) module on target.
 *
 * Crs module runs on the MCU together with real RCC, NVIC and GPIO modules and hardware.
 * Tests verify behavior which cannot be verified by unit tests (emulated registers): the
 * start of the trimming, the evaluation of the synchronization events by the hardware
 * (missing reference, LSE reference), the software synchronization event, the error
 * callback of the interrupt and the refusal to share the peripheral with the HSI48
 * trimming of the RCC module.
 *
 * Used resources:
 * - CRS, HSI48 oscillator (started by RCC module), LSE oscillator (reference of one test)
 * - TIM2 - reference time base 10 kHz (\ref ItCrs_Get_Time_ms)
 * - PB3 - the CRS_SYNC pin (configuration only, no signal is applied)
 * - no external wiring and no USB host. The LSE test needs the LSE crystal of the board and is
 *   ignored when the oscillator does not become ready.
 *
 * \note The frequency error counter of the CRS starts with the first synchronization event (measured
 *       on the boards: with no event at all, neither ESYNCF nor SYNCMISS is ever set). The tests of
 *       the missing reference generate one software synchronization event (CRS_CR.SWSYNC) to start
 *       the counter, then no further event comes and the counter reports SYNCMISS.
 * \note The RCC module starts the LSE only with its initialization (Rcc_Init() with the LSE crystal)
 *       and does not wait for it, the LSE test starts the crystal and waits for it itself.
 */

/* ============================= INCLUDES =================================== */
#include "unity.h"                          /* Unity testing framework        */
#include "IntegrationTesting.h"             /* Integration testing on target  */
#include "Crs_Port.h"                       /* Module under test              */
#include "Rcc_Port.h"                       /* Oscillators, HSI48 trimming    */
#include "Gpio_Port.h"                      /* Pin read-back                  */
#include "Tim_Port.h"                       /* Reference time base            */
/* ============================= TYPEDEFS =================================== */

/* ======================= FORWARD DECLARATIONS ============================= */

static void                 ItCrs_Init_RefTime         ( void );
static uint32_t             ItCrs_Get_Counter          ( void );
static uint32_t             ItCrs_Get_Time_ms          ( void );
static void                 ItCrs_Wait_Counts          ( uint32_t counts );
static crs_SyncState_t      ItCrs_Wait_SyncState       ( crs_SyncState_t required, uint32_t timeout_ms );
static void                 ItCrs_Wait_ErrorCnt        ( uint32_t timeout_ms );
static rcc_FunctionState_t  ItCrs_Wait_Lse             ( uint32_t timeout_ms );
static void                 ItCrs_Start_Lse            ( void );

static void                 ItCrs_Start_Hsi48          ( void );
static crs_Config_t         ItCrs_Get_Config           ( void );
static void                 ItCrs_Init_Running         ( const crs_Config_t * const config );

static void                 ItCrs_ErrorCallback        ( crs_Error_t errorMask );

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Reference timer (32-bit) */
#define IT_CRS_REF_TIM                      ( TIM_PERIPH_2 )

/** Counter frequency of the reference timer [Hz] */
#define IT_CRS_REF_FREQ_HZ                  ( 10000u )

/** Period of the reference timer (free running 32-bit counter) */
#define IT_CRS_REF_PERIOD                   ( 0xFFFFFFFFu )

/** Reference timer counts per millisecond */
#define IT_CRS_REF_COUNTS_PER_MS            ( IT_CRS_REF_FREQ_HZ / 1000u )

/** Time in which the missing reference is reported (counter runs out of its range after 1 ms) [ms] */
#define IT_CRS_NO_REFERENCE_WAIT_MS         ( 100u )

/** Time after which the synchronization missed flag is pending without a reference
 *  (the counter runs out of its range after 1 ms) [ms] */
#define IT_CRS_EVENT_PENDING_WAIT_MS        ( 10u )

/** Time in which the LSE oscillator has to be ready (start-up time of the crystal) [ms] */
#define IT_CRS_LSE_WAIT_MS                  ( 5000u )

/** Time in which the trimming against the LSE reaches the tolerance (about 40 steps of the trim at most) [ms] */
#define IT_CRS_LOCK_WAIT_MS                 ( 2000u )

/** Delay between two software synchronization events (reference timer counts of 0.1 ms),
 *  0.4 - 0.5 ms of the 1 ms period */
#define IT_CRS_SWSYNC_DELAY_COUNTS          ( 5u )

/** Synchronization frequency which does not fit the counter (480000 ticks) [Hz] */
#define IT_CRS_SYNC_OUT_OF_RANGE_HZ         ( 100u )

/** Reload value of the 1 kHz synchronization (48000 ticks) */
#define IT_CRS_USB_RELOAD                   ( 47999u )

/** Synchronization frequency of the LSE oscillator [Hz] */
#define IT_CRS_LSE_SYNC_HZ                  ( 32768u )

/** Interrupt priority used by tests */
#define IT_CRS_IRQ_PRIO                     ( 5u )

/** Start trim of the manual trimming test */
#define IT_CRS_TRIM_VALUE                   ( 40u )

/* ========================== LOCAL VARIABLES =============================== */

/** Count of error callback calls */
static volatile uint32_t                itCrs_ErrorCnt  = 0u;

/** Error mask passed to the last error callback */
static volatile crs_Error_t             itCrs_LastError = CRS_ERROR_NONE;

/* ============================= TEST SETUP ================================= */

void setUp( void )
{
    itCrs_ErrorCnt  = 0u;
    itCrs_LastError = CRS_ERROR_NONE;

    ItCrs_Init_RefTime();
}


void tearDown( void )
{
    /* Peripheral state is cleared by system reset after the test case, the LSE crystal of the LSE test
       (backup domain) is stopped here because it would keep running over the reset */
    (void)Rcc_Set_OscInactive( RCC_OSC_LSE );
}

/* =============================== TESTS ==================================== */

/*----------------------------- Init and trim --------------------------------*/

/**
 * \brief   Crs_Init() with default configuration leaves the trimming stopped.
 *
 * \details Initializes the module with the default configuration (USB start of frame, 1 kHz, 48 MHz),
 *          reads the state and the trim, then deinitializes the module.
 *
 * \par Expected results
 * - Crs_Init() returns CRS_REQUEST_OK, the state reads back CRS_SYNC_OFF.
 * - The trim reads back the default value (32), Crs_Deinit() returns CRS_REQUEST_OK.
 */
void It_Crs_Init_DefaultConfig_StoppedWithDefaultTrim( void )
{
    crs_Config_t    config;
    crs_SyncState_t syncState = CRS_SYNC_ERROR;
    crs_Trimming_t  trimming  = 0u;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_DefaultConfig( &config ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_OFF, syncState );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( CRS_TRIMMING_DEFAULT, trimming );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Deinit() );
}


/**
 * \brief   Crs_Init() rejects a synchronization frequency which does not fit the counter.
 *
 * \details Initializes the module with 100 Hz (480000 ticks, more than the 16-bit counter).
 *
 * \par Expected results
 * - Crs_Init() returns CRS_REQUEST_ERROR, the module is not initialized (Crs_Get_Trimming() returns
 *   CRS_REQUEST_ERROR).
 */
void It_Crs_Init_SyncFrequencyOutOfRange_ReturnsErrorNotInitialized( void )
{
    crs_Config_t   config;
    crs_Trimming_t trimming = 0u;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_DefaultConfig( &config ) );
    config.SyncFrequency = IT_CRS_SYNC_OUT_OF_RANGE_HZ;

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &trimming ) );
}


/**
 * \brief   Manual trim is written and read back while the automatic trimming is stopped.
 *
 * \details Initializes the module, writes the trim 40, reads it, starts the automatic trimming (HSI48
 *          running) and tries to write the trim again.
 *
 * \par Expected results
 * - The trim reads back 40, the trim is rejected (CRS_REQUEST_ERROR) while the automatic trimming runs.
 */
void It_Crs_Set_Trimming_Stopped_ReadsBackAndRejectedWhileRunning( void )
{
    crs_Config_t   config = ItCrs_Get_Config();
    crs_Trimming_t trimming = 0u;

    ItCrs_Start_Hsi48();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_Trimming( IT_CRS_TRIM_VALUE ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
    TEST_ASSERT_EQUAL_UINT32( IT_CRS_TRIM_VALUE, trimming );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimActive() );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Set_Trimming( CRS_TRIMMING_DEFAULT ) );
}


/**
 * \brief   The CRS_SYNC pin is configured as alternate function 10 of PB3.
 *
 * \details Initializes the pin and reads the mode and the alternate function back through the GPIO module.
 *
 * \par Expected results
 * - Crs_InitSyncGpio() returns CRS_REQUEST_OK, PB3 reads back the alternate function mode and the
 *   alternate function 10.
 */
void It_Crs_InitSyncGpio_PinPb3_AlternateFunction10( void )
{
    gpio_PinMode_t     pinMode = GPIO_PIN_MODE_ANALOG;
    gpio_AltFunction_t altFunc = GPIO_ALT_FUNC_0;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_InitSyncGpio( CRS_SYNC_PIN_PB3 ) );

    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Get_PinMode( GPIO_PORT_B, GPIO_PIN_ID_3, &pinMode ) );
    TEST_ASSERT_EQUAL( GPIO_PIN_MODE_ALTERNATE, pinMode );

    TEST_ASSERT_EQUAL( GPIO_REQUEST_OK, Gpio_Get_PinAltFunction( GPIO_PORT_B, GPIO_PIN_ID_3, &altFunc ) );
    TEST_ASSERT_EQUAL( GPIO_ALT_FUNC_10, altFunc );
}

/*---------------------------- Synchronization -------------------------------*/

/**
 * \brief   Missing reference is reported as the synchronization error.
 *
 * \details Starts the HSI48 oscillator, initializes the USB start of frame as the source (no USB host,
 *          no frame is sent) and starts the automatic trimming. One software synchronization event
 *          starts the counter (the counter does not run before the first event), then no further
 *          event comes and the counter runs out of its range (synchronization missed) within about
 *          1 ms. The events are evaluated by Crs_Task() (no callback is configured), the state is read
 *          by Crs_Get_SyncState().
 *
 * \par Expected results
 * - The state is CRS_SYNC_TRIMMING right after the start (no event evaluated yet).
 * - The state becomes CRS_SYNC_ERROR within 100 ms of the Crs_Task() calls.
 */
void It_Crs_AutoTrim_NoReference_ReportsSyncError( void )
{
    crs_Config_t    config    = ItCrs_Get_Config();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    ItCrs_Init_Running( &config );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_SoftwareSync() );

    syncState = ItCrs_Wait_SyncState( CRS_SYNC_ERROR, IT_CRS_NO_REFERENCE_WAIT_MS );

    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
}


/**
 * \brief   Without a synchronization event the counter does not start and no event is reported.
 *
 * \details Starts the HSI48 oscillator, initializes the USB start of frame as the source (no USB host,
 *          no frame is sent) and starts the automatic trimming. After 10 ms (ten times the period of
 *          the missed detection) the pending events are evaluated.
 *
 * \par Expected results
 * - Crs_Set_EventsClear() returns CRS_REQUEST_OK, the state stays CRS_SYNC_TRIMMING (neither the
 *   expected synchronization nor the synchronization missed event was set by the hardware).
 */
void It_Crs_AutoTrim_NoSyncEvent_CounterNotStartedNoEventReported( void )
{
    crs_Config_t    config    = ItCrs_Get_Config();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    ItCrs_Init_Running( &config );

    ItCrs_Wait_Counts( IT_CRS_EVENT_PENDING_WAIT_MS * IT_CRS_REF_COUNTS_PER_MS );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );
}


/**
 * \brief   Crs_Set_EventsClear() evaluates the pending error before it acknowledges the events.
 *
 * \details Starts the HSI48 oscillator, initializes the USB start of frame as the source (no USB host,
 *          no frame is sent, no callback) and starts the automatic trimming. One software synchronization
 *          event starts the counter, after 10 ms the synchronization missed flag is pending but nobody
 *          evaluated it (no Crs_Task() call, no interrupt). The state is read, then all events are
 *          acknowledged and the state is read again.
 *
 * \par Expected results
 * - The state read while the flag is pending is CRS_SYNC_TRIMMING (the getter does not evaluate the events).
 * - Crs_Set_EventsClear() returns CRS_REQUEST_OK, the state read afterwards is CRS_SYNC_ERROR (the pending
 *   error was evaluated before the flags were acknowledged).
 */
void It_Crs_Set_EventsClear_NoReference_EvaluatesErrorBeforeAcknowledge( void )
{
    crs_Config_t    config    = ItCrs_Get_Config();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    ItCrs_Init_Running( &config );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_SoftwareSync() );

    ItCrs_Wait_Counts( IT_CRS_EVENT_PENDING_WAIT_MS * IT_CRS_REF_COUNTS_PER_MS );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_TRIMMING, syncState );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_EventsClear( CRS_EVENT_ALL ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
}


/**
 * \brief   Error callback of the interrupt reports the missing reference.
 *
 * \details Initializes the USB start of frame as the source (no USB host) with the error callback,
 *          starts the automatic trimming and generates one software synchronization event, which
 *          starts the counter.
 *
 * \par Expected results
 * - The error callback is called from the interrupt within 100 ms.
 * - The error mask contains CRS_ERROR_SYNC_MISSED, the state is CRS_SYNC_ERROR.
 */
void It_Crs_Isr_NoReference_CallsErrorCallbackWithSyncMissed( void )
{
    crs_Config_t    config    = ItCrs_Get_Config();
    crs_SyncState_t syncState = CRS_SYNC_OFF;

    config.ErrorIsr    = ItCrs_ErrorCallback;
    config.IrqPriority = IT_CRS_IRQ_PRIO;

    ItCrs_Init_Running( &config );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_SoftwareSync() );

    ItCrs_Wait_ErrorCnt( IT_CRS_NO_REFERENCE_WAIT_MS );

    TEST_ASSERT_GREATER_OR_EQUAL_UINT32( 1u, itCrs_ErrorCnt );
    TEST_ASSERT_BITS_HIGH( (uint32_t)CRS_ERROR_SYNC_MISSED, (uint32_t)itCrs_LastError );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_SYNC_ERROR, syncState );
}


/**
 * \brief   Software synchronization events are captured by the counter.
 *
 * \details Starts the trimming with the USB start of frame as the source (no frame is sent), generates
 *          one software event, waits about 0.5 ms (half of the 1 ms period) and generates another one.
 *          The second event arrives while the counter counts down (before the expected event).
 *
 * \par Expected results
 * - Crs_Set_SoftwareSync() returns CRS_REQUEST_OK both times.
 * - The captured frequency error is below the reload value (47999 ticks) and its direction is
 *   CRS_ERROR_DIR_DOWN (the event came before the expected one).
 */
void It_Crs_Set_SoftwareSync_TwoEvents_CapturesErrorDown( void )
{
    crs_Config_t    config    = ItCrs_Get_Config();
    crs_FreqError_t freqError = { 0u, CRS_ERROR_DIR_UP };

    ItCrs_Init_Running( &config );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_SoftwareSync() );

    ItCrs_Wait_Counts( IT_CRS_SWSYNC_DELAY_COUNTS );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_SoftwareSync() );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_FrequencyError( &freqError ) );
    TEST_ASSERT_EQUAL( CRS_ERROR_DIR_DOWN, freqError.Direction );
    TEST_ASSERT_LESS_THAN_UINT32( IT_CRS_USB_RELOAD, freqError.Ticks );
}


/**
 * \brief   HSI48 is trimmed against the LSE oscillator.
 *
 * \details Starts the LSE crystal (Rcc_Init() with the LSE crystal) and the HSI48 oscillator, waits for
 *          the LSE (the crystal start-up takes up to 5 s),
 *          initializes the LSE (32768 Hz) as the source, starts the automatic trimming and waits for
 *          the synchronization state OK.
 *
 * \par Expected results
 * - The state CRS_SYNC_OK is reached within 2 s (the error is inside the tolerance limit).
 * - The trim read back is inside the trimming range.
 * - The test is ignored when the LSE does not become ready (no crystal on the board).
 */
void It_Crs_AutoTrim_Lse_ReachesSyncOk( void )
{
    crs_Config_t        config    = ItCrs_Get_Config();
    crs_SyncState_t     syncState = CRS_SYNC_OFF;
    crs_Trimming_t      trimming  = 0u;
    rcc_FunctionState_t lseState  = RCC_FUNCTION_INACTIVE;

    config.SyncSource    = CRS_SYNC_SRC_LSE;
    config.SyncFrequency = IT_CRS_LSE_SYNC_HZ;

    ItCrs_Start_Lse();
    ItCrs_Start_Hsi48();

    lseState = ItCrs_Wait_Lse( IT_CRS_LSE_WAIT_MS );

    if( RCC_FUNCTION_ACTIVE == lseState )
    {
        TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
        TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimActive() );

        syncState = ItCrs_Wait_SyncState( CRS_SYNC_OK, IT_CRS_LOCK_WAIT_MS );

        TEST_ASSERT_EQUAL( CRS_SYNC_OK, syncState );

        TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_Trimming( &trimming ) );
        TEST_ASSERT_LESS_OR_EQUAL_UINT32( CRS_TRIMMING_MAX, trimming );
    }
    else
    {
        TEST_IGNORE_MESSAGE( "LSE oscillator is not ready (no crystal)" );
    }
}

/*------------------------- Sharing with the RCC module ----------------------*/

/**
 * \brief   Crs_Init() refuses to configure the CRS while the HSI48 trimming of the RCC module runs.
 *
 * \details Starts the HSI48 trimming by the RCC module, initializes the Crs module, stops the trimming
 *          by the RCC module and initializes the Crs module again.
 *
 * \par Expected results
 * - The first Crs_Init() returns CRS_REQUEST_ERROR (the peripheral is driven by the RCC module).
 * - After Rcc_Set_Hsi48TrimInactive() the second Crs_Init() returns CRS_REQUEST_OK.
 */
void It_Crs_Init_RccTrimmingRunning_ReturnsErrorUntilStopped( void )
{
    crs_Config_t config = ItCrs_Get_Config();

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_Hsi48TrimActive( RCC_HSI48_TRIM_SRC_USB_SOF ) );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Init( &config ) );

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_Hsi48TrimInactive() );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( &config ) );
}


/**
 * \brief   Crs_Deinit() stops the trimming and the module is not usable afterwards.
 *
 * \details Starts the trimming, deinitializes the module and reads the state and the trim.
 *
 * \par Expected results
 * - Crs_Deinit() returns CRS_REQUEST_OK, Crs_Get_SyncState() and Crs_Get_Trimming() return CRS_REQUEST_ERROR.
 */
void It_Crs_Deinit_Running_StopsTrimming( void )
{
    crs_Config_t    config    = ItCrs_Get_Config();
    crs_SyncState_t syncState = CRS_SYNC_OFF;
    crs_Trimming_t  trimming  = 0u;

    ItCrs_Init_Running( &config );

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Deinit() );

    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_SyncState( &syncState ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_ERROR, Crs_Get_Trimming( &trimming ) );
}

/* ========================== LOCAL FUNCTIONS =============================== */

/**
 * \brief Initializes and starts reference time base (TIM2, 10 kHz, free running 32-bit).
 */
static void ItCrs_Init_RefTime( void )
{
    tim_PeriphConfig_t timConfig;

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_DefaultConfig( &timConfig ) );
    timConfig.PeriphId         = IT_CRS_REF_TIM;
    timConfig.TimerFrequency   = IT_CRS_REF_FREQ_HZ;
    timConfig.RefreshFrequency = 1u;

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Init( &timConfig ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Set_Period( IT_CRS_REF_TIM, IT_CRS_REF_PERIOD ) );
    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Start( IT_CRS_REF_TIM ) );
}


/**
 * \brief Returns the counter of the reference timer (counts of 0.1 ms since \ref ItCrs_Init_RefTime).
 *
 * \return Counter of the reference timer
 */
static uint32_t ItCrs_Get_Counter( void )
{
    tim_Counter_t counter = 0u;

    TEST_ASSERT_EQUAL( TIM_REQUEST_OK, Tim_Get_Counter( IT_CRS_REF_TIM, &counter ) );

    return ( counter );
}


/**
 * \brief Returns the reference time since \ref ItCrs_Init_RefTime.
 *
 * \return Reference time [ms]
 */
static uint32_t ItCrs_Get_Time_ms( void )
{
    return ( ItCrs_Get_Counter() / IT_CRS_REF_COUNTS_PER_MS );
}


/**
 * \brief Waits for the counts of the reference timer.
 *
 * \param counts [in]: Counts to wait (the real time is shorter by up to one count)
 */
static void ItCrs_Wait_Counts( uint32_t counts )
{
    uint32_t       nowCount = ItCrs_Get_Counter();
    const uint32_t endCount = nowCount + counts;

    for( ; endCount > nowCount; nowCount = ItCrs_Get_Counter() )
    {
        /* Waiting for the reference timer */
    }
}


/**
 * \brief Waits until the synchronization state is reached (the events are evaluated by \ref Crs_Task
 *        and the stored state is read by \ref Crs_Get_SyncState).
 *
 * \param required   [in]: Required synchronization state
 * \param timeout_ms [in]: Maximal time of waiting [ms]
 *
 * \return Last synchronization state read
 */
static crs_SyncState_t ItCrs_Wait_SyncState( crs_SyncState_t required, uint32_t timeout_ms )
{
    crs_SyncState_t syncState = CRS_SYNC_OFF;
    uint32_t        nowTime   = ItCrs_Get_Time_ms();
    const uint32_t  endTime   = nowTime + timeout_ms;

    for( ;
         ( endTime  >  nowTime   ) &&
         ( required != syncState );
         nowTime = ItCrs_Get_Time_ms() )
    {
        Crs_Task();

        TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_SyncState( &syncState ) );
    }

    return ( syncState );
}


/**
 * \brief Waits until the error callback was called (the state is not polled, the interrupt serves the events).
 *
 * \param timeout_ms [in]: Maximal time of waiting [ms]
 */
static void ItCrs_Wait_ErrorCnt( uint32_t timeout_ms )
{
    uint32_t       nowTime = ItCrs_Get_Time_ms();
    const uint32_t endTime = nowTime + timeout_ms;

    for( ;
         ( endTime >  nowTime        ) &&
         ( 0u      == itCrs_ErrorCnt );
         nowTime = ItCrs_Get_Time_ms() )
    {
        /* Waiting for the callback */
    }
}


/**
 * \brief Waits until the LSE oscillator is ready (the start-up of the crystal takes up to seconds).
 *
 * \param timeout_ms [in]: Maximal time of waiting [ms]
 *
 * \return State of the LSE oscillator at the end of the waiting
 */
static rcc_FunctionState_t ItCrs_Wait_Lse( uint32_t timeout_ms )
{
    rcc_FunctionState_t lseState = RCC_FUNCTION_INACTIVE;
    uint32_t            nowTime  = ItCrs_Get_Time_ms();
    const uint32_t      endTime  = nowTime + timeout_ms;

    for( ;
         ( endTime              >  nowTime  ) &&
         ( RCC_FUNCTION_ACTIVE  != lseState );
         nowTime = ItCrs_Get_Time_ms() )
    {
        TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_OscState( RCC_OSC_LSE, &lseState ) );
    }

    return ( lseState );
}


/**
 * \brief Starts the LSE crystal: Rcc_Init() with the default clock configuration and the LSE crystal
 *        (the RCC module starts the LSE only in its initialization and does not wait for the start-up,
 *        the start-up is awaited by \ref ItCrs_Wait_Lse).
 */
static void ItCrs_Start_Lse( void )
{
    rcc_ConfigStruct_t rccConfig;

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Get_DefaultConfig( &rccConfig ) );
    rccConfig.LSE_ClockType = RCC_LSE_TYPE_CRYSTAL;

    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Init( &rccConfig ) );
}


/**
 * \brief Starts the HSI48 oscillator (the oscillator to trim is not started by the Crs module).
 */
static void ItCrs_Start_Hsi48( void )
{
    TEST_ASSERT_EQUAL( RCC_REQUEST_OK, Rcc_Set_OscActive( RCC_OSC_HSI48 ) );
}


/**
 * \brief Returns the default configuration (USB start of frame, 1 kHz, 48 MHz).
 *
 * \return CRS configuration
 */
static crs_Config_t ItCrs_Get_Config( void )
{
    crs_Config_t config;

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Get_DefaultConfig( &config ) );

    return ( config );
}


/**
 * \brief Starts the HSI48 oscillator, initializes the module and starts the automatic trimming.
 *
 * \param config [in]: CRS configuration
 */
static void ItCrs_Init_Running( const crs_Config_t * const config )
{
    ItCrs_Start_Hsi48();

    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Init( config ) );
    TEST_ASSERT_EQUAL( CRS_REQUEST_OK, Crs_Set_AutoTrimActive() );
}


/**
 * \brief Error callback - counts the calls and stores the error mask.
 *
 * \param errorMask [in]: Errors reported by the hardware
 */
static void ItCrs_ErrorCallback( crs_Error_t errorMask )
{
    itCrs_LastError = errorMask;
    itCrs_ErrorCnt++;
}
