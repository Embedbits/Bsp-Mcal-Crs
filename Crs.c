/**
 * \author Mr.Nobody
 * \file Crs.c
 * \ingroup Crs
 * \brief Crs module common functionality
 *
 * # Introduction #
 * The clock recovery system (CRS) trims the 48 MHz internal oscillator (HSIUSB48) against a
 * synchronization signal (start of frame of the USB, LSE, signal on the CRS_SYNC pin). A 16-bit
 * down counter is reloaded by every synchronization event and counts the ticks of the oscillator.
 * The counter value at the event (CRS_ISR.FECAP, direction FEDIR) is the frequency error, which
 * the hardware evaluates against the error limit (CRS_CFGR.FELIM) and corrects by one or two
 * steps of the trim (automatic trimming).
 *
 * # Configuration #
 * The reload value is the number of ticks between two synchronization events minus one:
 * <tt>RELOAD = round( fTARGET / fSYNC ) - 1</tt> (fSYNC is the frequency after the prescaler).
 * The error limit is the half of the typical trimming step of the oscillator in ticks (formula of
 * the reference manual RM0490 7.4.6, typical step 0.11 % of the datasheet DS14693 Table 42), rounded
 * up: <tt>FELIM = ceil( ( RELOAD + 1 ) * 0.11 % / 2 )</tt> (27 for 48000 ticks; the reset value 34
 * of CRS_CFGR.FELIM belongs to the generic 0.14 % step of the reference manual). The combination is
 * accepted when the reload value fits the counter and is higher than 128 * FELIM (the range of the
 * synchronization missed detection, reference manual).
 *
 * # Synchronization state #
 * The flags of the status register are sticky events. The module evaluates them in three places
 * only: the interrupt handler, \ref Crs_Task and \ref Crs_Set_EventsClear. The evaluation derives
 * the synchronization state of the last event, stores it and acknowledges the flags, so the stored
 * state follows the events:
 * - the error event (trim limit, synchronization missed, out of range) - \ref CRS_SYNC_ERROR,
 * - the warning event (error above three times the limit) - \ref CRS_SYNC_WARNING,
 * - the OK event with the captured error below the limit - \ref CRS_SYNC_OK, otherwise
 *   (one trimming step is still needed) \ref CRS_SYNC_TRIMMING.
 * The frequency error counter starts with the first synchronization event (measured on the STM32H5
 * boards, the reference manual does not say it, not verified on the STM32C071): when the reference
 * never arrives after
 * \ref Crs_Set_AutoTrimActive, the hardware sets neither the expected synchronization nor the
 * synchronization missed event and the state stays \ref CRS_SYNC_TRIMMING. The synchronization
 * missed event reports a reference which stops after it ran. The application supervises a reference
 * which never comes by its own timeout (\ref Crs_Set_SoftwareSync starts the counter by software).
 * The interrupt handler acknowledges every flag and calls the callbacks, \ref Crs_Task acknowledges
 * the flags without enabled interrupt only and \ref Crs_Set_EventsClear acknowledges the events
 * selected by the application, after the evaluation of all pending events and without a callback.
 * The initialization, the start and the stop of the trimming clear all flags without evaluation (an
 * event of an earlier run is not kept).
 *
 * The getters (\ref Crs_Get_SyncState and the others) have no side effect: \ref Crs_Get_SyncState
 * returns the stored state, it does not read and clear the flags, writes no register and does not
 * change the state of the module. The stored state is up to date only when the application calls
 * \ref Crs_Task periodically, uses the callbacks (the interrupt handler evaluates the events) or
 * calls \ref Crs_Set_EventsClear before it reads the state, otherwise the stored state is stale.
 *
 * \note  The CRS peripheral has to be driven by one driver only (the Rcc module of the STM32C0 has
 *        no HSIUSB48 trimming of its own). The initialization is refused while the trimming runs.
 * \note  The CRS exists on the STM32C071 only. On the other lines (no CRS macro of the device
 *        header) every function of the module returns \ref CRS_REQUEST_ERROR and no register is
 *        accessed. The interrupt vector is shared with the RCC (NVIC_PERIPH_IRQ_RCC_CRS).
 *
 */
/* ============================== INCLUDES ================================== */
#include "Crs.h"                            /* Self include                   */
#include "Crs_Port.h"                       /* Own port file include          */
#include "Crs_Types.h"                      /* Module types definitions       */
#include "Crs_Reg.h"                        /* Register access                */
#include "Gpio_Port.h"                      /* GPIO handler functionality     */
#include "Nvic_Port.h"                      /* NVIC handler functionality     */
#include "Rcc_Port.h"                       /* RCC handler functionality      */

#if defined(CRS)
/* ============================== TYPEDEFS ================================== */

/** \brief Runtime data of the module */
typedef struct
{
    crs_FunctionState_t     InitState;       /**< Module is initialized (set by Crs_Init)                  */
    crs_FunctionState_t     TrimState;       /**< Trimming is started (Crs_Set_AutoTrimActive)             */
    crs_SyncState_t         SyncState;       /**< State derived from the last processed event              */
    crs_Ticks_t             ErrorLimit;      /**< Frequency error limit in ticks (OK state evaluation)     */
    crs_IrqMask_t           IrqMask;         /**< Interrupt sources enabled by the module                  */
    crs_ExpectedSyncIsr_t  *ExpectedSyncIsr; /**< Expected synchronization callback                        */
    crs_SyncOkIsr_t        *SyncOkIsr;       /**< Synchronization OK callback                              */
    crs_SyncWarningIsr_t   *SyncWarningIsr;  /**< Synchronization warning callback                         */
    crs_ErrorIsr_t         *ErrorIsr;        /**< Synchronization error callback                           */
}   crs_RuntimeData_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static crs_RequestState_t   Crs_Calc_Config         ( const crs_Config_t * const crsConfig,
                                                      crs_CalcConfig_t * const calcConfig );
static crs_RequestState_t   Crs_Calc_Reload         ( crs_FreqHz_t targetFreq,
                                                      crs_FreqHz_t syncFreq,
                                                      crs_CalcConfig_t * const calcConfig );

static crs_RequestState_t   Crs_Set_Hardware        ( const crs_Config_t * const crsConfig,
                                                      const crs_CalcConfig_t * const calcConfig );
static crs_RequestState_t   Crs_Set_Registers       ( const crs_Config_t * const crsConfig,
                                                      const crs_CalcConfig_t * const calcConfig );
static crs_RequestState_t   Crs_Set_IsrConfig       ( const crs_Config_t * const crsConfig );
static void                 Crs_Reset_RuntimeData   ( void );

static crs_IrqMask_t        Crs_Get_IrqMask         ( const crs_Config_t * const crsConfig );
static crs_EventMask_t      Crs_Get_IrqEvents       ( crs_IrqMask_t irqMask );
static crs_Error_t          Crs_Get_ErrorMask       ( crs_EventMask_t events );
static crs_SyncState_t      Crs_Get_OkState         ( void );

static crs_EventMask_t      Crs_Process_Events      ( crs_EventMask_t ackEvents );
static void                 Crs_Poll_Events         ( void );

static void                 Crs_IsrHandler          ( void );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Value of major version of SW module */
#define CRS_MAJOR_VERSION               ( 0u )

/** Value of minor version of SW module */
#define CRS_MINOR_VERSION               ( 1u )

/** Value of patch version of SW module */
#define CRS_PATCH_VERSION               ( 0u )

/** Number of parts per million in one (relative values are given in ppm) */
#define CRS_PPM_DIVIDER                 ( 1000000u )

/** Divisor used to round integer division to the nearest value */
#define CRS_ROUNDING_DIV                ( 2u )

/** Nominal frequency of the HSIUSB48 oscillator */
#define CRS_HSI48_NOMINAL_HZ            ( 48000000u )

/**
 * Coverage of the trimming of the HSIUSB48 accepted for the target frequency in ppm (+-6 %, the
 * minimum coverage of the trim field, datasheet DS14693 Rev 2 Table 42: +-64 steps, minimum
 * +-6 %, typical +-7 %)
 */
#define CRS_TRIM_COVERAGE_PPM           ( 60000u )

/** Lowest target frequency (the trimming coverage below the nominal frequency) */
#define CRS_TARGET_FREQ_MIN_HZ          ( CRS_HSI48_NOMINAL_HZ - \
                                          ( ( CRS_HSI48_NOMINAL_HZ / CRS_PPM_DIVIDER ) * CRS_TRIM_COVERAGE_PPM ) )

/** Highest target frequency (the trimming coverage above the nominal frequency) */
#define CRS_TARGET_FREQ_MAX_HZ          ( CRS_HSI48_NOMINAL_HZ + \
                                          ( ( CRS_HSI48_NOMINAL_HZ / CRS_PPM_DIVIDER ) * CRS_TRIM_COVERAGE_PPM ) )

/** Typical trimming step of the HSIUSB48 in ppm (DS14693 Table 42: 0.11 %), the base of the error limit */
#define CRS_TRIM_STEP_PPM               ( 1100u )

/** Divisor of the error limit calculation: ppm divider and one half of the trimming step */
#define CRS_ERROR_LIMIT_DIV             ( CRS_PPM_DIVIDER * CRS_ROUNDING_DIV )

/**
 * Difference between the number of ticks of one period and the reload value
 * (the counter reaches zero at the expected event)
 */
#define CRS_RELOAD_OFFSET               ( 1u )

/** Offset which turns the integer division of the error limit to the division rounded up */
#define CRS_ERROR_LIMIT_ROUND_UP        ( CRS_ERROR_LIMIT_DIV - 1u )

/** Lowest number of ticks between two synchronization events */
#define CRS_TICKS_MIN                   ( 1u )

/** Highest number of ticks between two synchronization events (reload value + 1) */
#define CRS_TICKS_MAX                   ( CRS_REG_RELOAD_MAX + CRS_RELOAD_OFFSET )

/** Factor of the range of the synchronization missed detection (counts above zero = limit * factor) */
#define CRS_OUTRANGE_FACTOR             ( 128u )

/** Default synchronization frequency (start of frame of the USB) */
#define CRS_DEFAULT_SYNC_FREQ_HZ        ( 1000u )

/** Default interrupt priority used by \ref Crs_Get_DefaultConfig */
#define CRS_DEFAULT_IRQ_PRIO            ( 0u )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief Valid pins of the CRS_SYNC signal */
static const crs_SyncPin_t crs_SyncPinLut[] =
{
    CRS_SYNC_PIN_PA8,
    CRS_SYNC_PIN_PF0,
};

/** Count of items of the list of valid pins of the CRS_SYNC signal */
#define CRS_SYNC_PIN_LUT_SIZE           ( sizeof( crs_SyncPinLut ) / sizeof( crs_SyncPinLut[ 0u ] ) )


/** \brief Runtime data of the module */
static volatile crs_RuntimeData_t crs_RuntimeData =
{
    .InitState       = CRS_FUNCTION_INACTIVE,
    .TrimState       = CRS_FUNCTION_INACTIVE,
    .SyncState       = CRS_SYNC_OFF,
    .ErrorLimit      = 0u,
    .IrqMask         = CRS_IRQ_NONE,
    .ExpectedSyncIsr = CRS_NULL_PTR,
    .SyncOkIsr       = CRS_NULL_PTR,
    .SyncWarningIsr  = CRS_NULL_PTR,
    .ErrorIsr        = CRS_NULL_PTR,
};

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Returns module SW version
 *
 * \return Module SW version
 */
crs_ModuleVersion_t Crs_Get_ModuleVersion( void )
{
    crs_ModuleVersion_t retVersion;

    retVersion.Major = CRS_MAJOR_VERSION;
    retVersion.Minor = CRS_MINOR_VERSION;
    retVersion.Patch = CRS_PATCH_VERSION;

    return (retVersion);
}


/**
 * \brief Initializes the clock recovery system, the trimming stays stopped.
 *
 * The reload value of the counter and the frequency error limit are calculated from the target
 * frequency and the synchronization frequency, the source, the prescaler, the polarity, the
 * limit, the reload value and the start trim are written (read-back verification of every write)
 * and the event flags are cleared. Sequence: peripheral clock (RCC), check that the trimming does
 * not run, interrupt deactivation (NVIC), configuration, interrupt configuration and activation
 * when a callback is configured. The trimming is started by \ref Crs_Set_AutoTrimActive.
 *
 * \note  A callback activates the interrupt of its event only. The ISR evaluates all events and
 *        acknowledges all flags. Without any callback the interrupt is not used, the state is
 *        evaluated by \ref Crs_Task or \ref Crs_Set_EventsClear and read by \ref Crs_Get_SyncState.
 * \note  A synchronization source which needs a pin (\ref CRS_SYNC_SRC_PIN) requires the pin
 *        configured by \ref Crs_InitSyncGpio. The LSE and the HSIUSB48 are started by the RCC module.
 *
 * \pre   The configuration has to be valid (all items of the lists, trim, target frequency inside
 *        the trimming coverage of the HSIUSB48, combination of the target and the synchronization
 *        frequency fitting the 16-bit counter) and the trimming must not run (it is stopped by
 *        \ref Crs_Set_AutoTrimInactive; the trimming of the RCC module is not touched), otherwise
 *        \ref CRS_REQUEST_ERROR is returned and nothing is changed. Failure after the first change
 *        (clock, interrupt, mismatch of the read-back) deinitializes the module (\ref Crs_Deinit)
 *        and returns \ref CRS_REQUEST_ERROR.
 *
 * \param crsConfig [in]: Pointer to CRS configuration, see \ref crs_Config_t. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Init( const crs_Config_t * const crsConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;
    crs_CalcConfig_t   calcConfig;

    if( CRS_NULL_PTR != crsConfig )
    {
        /*------------- Configuration calculation and validation -------------*/
        retState = Crs_Calc_Config( crsConfig, &calcConfig );

        /*------------------------- Hardware configuration -------------------*/
        if( CRS_REQUEST_OK == retState )
        {
            retState = Crs_Set_Hardware( crsConfig, &calcConfig );
        }
        else
        {
            /* Invalid configuration, nothing is written */
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Deinitializes module Crs
 *
 * Disables the interrupt (NVIC and the enable bits), stops the trimming, clears the event
 * flags, disables the peripheral clock and removes the callbacks. The oscillator keeps the last
 * trim value. A module which is not initialized touches no register of the CRS.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR (the
 *         module is deinitialized anyway).
 */
crs_RequestState_t Crs_Deinit( void )
{
    crs_RequestState_t        retState  = CRS_REQUEST_OK;
    const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_RCC_CRS );

    if( NVIC_REQUEST_OK != nvicState )
    {
        retState = CRS_REQUEST_ERROR;
    }
    else
    {
        /* Interrupt is deactivated */
    }

    if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )
    {
        const crs_RequestState_t stopState = Crs_Reg_Set_TrimmingStop();
        const crs_RequestState_t irqState  = Crs_Reg_Set_IrqMask( CRS_IRQ_NONE );
        const rcc_RequestState_t rccState  = Rcc_Set_PeriphInactive( RCC_PERIPH_CRS );

        if( ( CRS_REQUEST_OK != stopState ) ||
            ( CRS_REQUEST_OK != irqState  ) ||
            ( RCC_REQUEST_OK != rccState  )    )
        {
            retState = CRS_REQUEST_ERROR;
        }
        else
        {
            /* Trimming is stopped, interrupts and clock are disabled */
        }
    }
    else
    {
        /* Module is not initialized, registers are not touched */
    }

    Crs_Reset_RuntimeData();

    return ( retState );
}


/**
 * \brief Main task of module Crs
 *
 * Evaluates the synchronization events while the trimming runs (polling mode): the stored
 * synchronization state is updated from the pending events and the events without an enabled
 * interrupt are acknowledged. The events with an enabled interrupt are acknowledged by the
 * interrupt handler. Nothing is done while the trimming is stopped or the module is not
 * initialized.
 *
 * \note  \ref Crs_Get_SyncState does not evaluate the events, it returns the stored state. The
 *        task shall be called periodically (or the callbacks used, or \ref Crs_Set_EventsClear
 *        called before the state is read), otherwise the stored state is stale.
 */
void Crs_Task( void )
{
    Crs_Poll_Events();
}


/**
 * \brief Fills configuration structure with default values.
 *
 * Default configuration: USB start of frame (1 kHz) as the synchronization source, target
 * frequency 48 MHz, prescaler 1, rising edge, start trim in the middle of the range, no
 * callback, interrupt priority 0.
 *
 * \param crsConfig [out]: Pointer to store default configuration. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Get_DefaultConfig( crs_Config_t * const crsConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( CRS_NULL_PTR != crsConfig )
    {
        crsConfig->SyncSource      = CRS_SYNC_SRC_USB_SOF;
        crsConfig->SyncFrequency   = CRS_DEFAULT_SYNC_FREQ_HZ;
        crsConfig->TargetFrequency = CRS_HSI48_NOMINAL_HZ;
        crsConfig->SyncPrescaler   = CRS_SYNC_PRESCALER_DIV_1;
        crsConfig->SyncPolarity    = CRS_SYNC_POLARITY_RISING;
        crsConfig->StartTrimming   = CRS_TRIMMING_DEFAULT;
        crsConfig->ExpectedSyncIsr = CRS_NULL_PTR;
        crsConfig->SyncOkIsr       = CRS_NULL_PTR;
        crsConfig->SyncWarningIsr  = CRS_NULL_PTR;
        crsConfig->ErrorIsr        = CRS_NULL_PTR;
        crsConfig->IrqPriority     = CRS_DEFAULT_IRQ_PRIO;

        retState = CRS_REQUEST_OK;
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Starts the automatic trimming of the HSIUSB48 oscillator.
 *
 * The event flags are cleared and the frequency error counter and the automatic trimming are
 * enabled (read-back verification). From now the hardware adjusts the trim after every
 * synchronization event, the trim written by \ref Crs_Init is the start value.
 *
 * \pre   Module shall be initialized by \ref Crs_Init and the HSIUSB48 oscillator shall run (it is
 *        started by the RCC module, e.g. as the kernel clock of a peripheral); otherwise
 *        \ref CRS_REQUEST_ERROR and no register is changed. Trimming already started returns
 *        \ref CRS_REQUEST_OK.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Set_AutoTrimActive( void )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )
    {
        if( CRS_FUNCTION_INACTIVE == crs_RuntimeData.TrimState )
        {
            rcc_FunctionState_t      oscState = RCC_FUNCTION_INACTIVE;
            const rcc_RequestState_t rccState = Rcc_Get_OscState( RCC_OSC_HSIUSB48, &oscState );

            if( ( RCC_REQUEST_OK      == rccState ) &&
                ( RCC_FUNCTION_ACTIVE == oscState )    )
            {
                /* State is set before the start, the interrupt can come right after it */
                crs_RuntimeData.SyncState = CRS_SYNC_TRIMMING;
                crs_RuntimeData.TrimState = CRS_FUNCTION_ACTIVE;

                retState = Crs_Reg_Set_TrimmingStart();

                if( CRS_REQUEST_OK != retState )
                {
                    crs_RuntimeData.TrimState = CRS_FUNCTION_INACTIVE;
                    crs_RuntimeData.SyncState = CRS_SYNC_OFF;

                    (void)Crs_Reg_Set_TrimmingStop();
                }
                else
                {
                    /* Trimming is running */
                }
            }
            else
            {
                /* The oscillator to trim does not run */
                retState = CRS_REQUEST_ERROR;
            }
        }
        else
        {
            /* Trimming is running already */
            retState = CRS_REQUEST_OK;
        }
    }
    else
    {
        /* Module is not initialized */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Stops the automatic trimming of the HSIUSB48 oscillator.
 *
 * The frequency error counter and the automatic trimming are disabled (read-back verification)
 * and the event flags are cleared. The oscillator keeps the last trim value, the configuration can
 * be changed (\ref Crs_Init) and the trim can be written (\ref Crs_Set_Trimming).
 *
 * \pre   Module shall be initialized by \ref Crs_Init; otherwise \ref CRS_REQUEST_ERROR and no
 *        register is changed. Trimming already stopped returns \ref CRS_REQUEST_OK.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Set_AutoTrimInactive( void )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )
    {
        if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.TrimState )
        {
            retState = Crs_Reg_Set_TrimmingStop();

            if( CRS_REQUEST_OK == retState )
            {
                crs_RuntimeData.TrimState = CRS_FUNCTION_INACTIVE;
                crs_RuntimeData.SyncState = CRS_SYNC_OFF;
            }
            else
            {
                /* Stop is not confirmed, the module keeps the trimming state */
            }
        }
        else
        {
            /* Trimming is stopped already */
            retState = CRS_REQUEST_OK;
        }
    }
    else
    {
        /* Module is not initialized */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the trim of the HSIUSB48 oscillator (manual trimming).
 *
 * The trim is written with the read-back verification. It is the start value of the automatic
 * trimming or the final value of the manual trimming (e.g. the value stored from the last run).
 *
 * \pre   Module shall be initialized by \ref Crs_Init, the automatic trimming shall be stopped
 *        (the trim is controlled by the hardware while it runs) and the trim shall not be above
 *        \ref CRS_TRIMMING_MAX; otherwise \ref CRS_REQUEST_ERROR and no register is changed.
 *
 * \param trimming [in]: Trim value (\ref CRS_TRIMMING_MIN ... \ref CRS_TRIMMING_MAX)
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Set_Trimming( crs_Trimming_t trimming )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_FUNCTION_ACTIVE   == crs_RuntimeData.InitState ) &&
        ( CRS_FUNCTION_INACTIVE == crs_RuntimeData.TrimState )    )
    {
        retState = Crs_Reg_Set_Trimming( trimming );
    }
    else
    {
        /* Module is not initialized or the trim is controlled by the hardware */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the current trim of the HSIUSB48 oscillator.
 *
 * The trim is the value adjusted by the hardware while the automatic trimming runs.
 *
 * \pre   Module shall be initialized by \ref Crs_Init; otherwise \ref CRS_REQUEST_ERROR.
 *
 * \param trimming [out]: Pointer to store the trim value. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Get_Trimming( crs_Trimming_t * const trimming )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR        != trimming                  ) &&
        ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )    )
    {
        *trimming = Crs_Reg_Get_Trimming();

        retState = CRS_REQUEST_OK;
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Generates one synchronization event by software.
 *
 * The event reloads the counter like an event of the synchronization source (a test, or a one-shot
 * calibration against a time base of the application).
 *
 * \pre   Module shall be initialized by \ref Crs_Init and the trimming shall run (the counter
 *        is disabled otherwise and the event would be lost); otherwise \ref CRS_REQUEST_ERROR
 *        and no register is changed.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Set_SoftwareSync( void )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState ) &&
        ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.TrimState )    )
    {
        retState = Crs_Reg_Generate_Sync();
    }
    else
    {
        /* Module is not initialized or the counter does not run */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the synchronization state of the trimmed oscillator.
 *
 * The state follows the last synchronization event evaluated by the module (see the description
 * of the module). The function returns the stored state only: it has no side effect, it does not
 * evaluate the pending events, does not acknowledge a flag, writes no register, touches no clock
 * and changes neither the configuration nor the state of the module. Repeated calls return the
 * same state until the events are evaluated by the interrupt handler, \ref Crs_Task or
 * \ref Crs_Set_EventsClear.
 *
 * \note  \ref CRS_SYNC_OFF is returned while the trimming is stopped, \ref CRS_SYNC_TRIMMING
 *        after the start until the first evaluated synchronization event, \ref CRS_SYNC_ERROR
 *        remains until a later evaluated event shows another state (the missing reference is
 *        reported once).
 * \note  Events which are pending but not evaluated yet are not visible in the returned state.
 *        The application shall call \ref Crs_Task periodically, use the callbacks, or call
 *        \ref Crs_Set_EventsClear before it reads the state, otherwise the state is stale.
 *
 * \pre   Module shall be initialized by \ref Crs_Init; otherwise \ref CRS_REQUEST_ERROR and
 *        the output is not changed.
 *
 * \param syncState [out]: Pointer to store the synchronization state. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Get_SyncState( crs_SyncState_t * const syncState )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR        != syncState                 ) &&
        ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )    )
    {
        if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.TrimState )
        {
            *syncState = crs_RuntimeData.SyncState;
        }
        else
        {
            *syncState = CRS_SYNC_OFF;
        }

        retState = CRS_REQUEST_OK;
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the frequency error captured at the last synchronization event.
 *
 * The error is the value of the counter at the event (ticks of the 48 MHz clock) and the
 * direction (up: the oscillator is faster than the target). The values are kept after the
 * trimming is stopped, zero up is returned before the first event. The function only reads the
 * status register: no flag is acknowledged and no state of the module is changed.
 *
 * \pre   Module shall be initialized by \ref Crs_Init; otherwise \ref CRS_REQUEST_ERROR and
 *        the output is not changed.
 *
 * \param frequencyError [out]: Pointer to store the error and its direction. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Get_FrequencyError( crs_FreqError_t * const frequencyError )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR        != frequencyError            ) &&
        ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )    )
    {
        *frequencyError = Crs_Reg_Get_FreqError();

        retState = CRS_REQUEST_OK;
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Evaluates the pending events and acknowledges the selected ones (clears their flags).
 *
 * The flags of the status register are sticky, the getters never clear them. The function first
 * evaluates all pending events (the stored synchronization state is updated exactly as by
 * \ref Crs_Task and by the interrupt handler, so no event is lost) and then acknowledges the
 * pending events which are selected by the mask. No callback is called, the acknowledged events
 * are not reported to the callbacks (also when the interrupt of the event is enabled).
 *
 * \note  The three error events (\ref CRS_EVENT_TRIM_LIMIT, \ref CRS_EVENT_SYNC_MISSED,
 *        \ref CRS_EVENT_SYNC_OUT_OF_RANGE) share one acknowledge bit of the hardware: when at least
 *        one pending error event is selected, all pending error events are acknowledged (their
 *        evaluation is already stored as \ref CRS_SYNC_ERROR). Events which are not selected stay
 *        pending (for \ref Crs_Task or the interrupt handler). An empty mask (\ref CRS_EVENT_NONE)
 *        evaluates the events and acknowledges none.
 * \note  While the trimming is stopped the state is not changed (\ref CRS_SYNC_OFF), the pending
 *        selected flags are acknowledged as by the interrupt handler (the start and the stop of
 *        the trimming clear all flags, so none is expected). The function is not refused then.
 *
 * \pre   Module shall be initialized by \ref Crs_Init and the mask shall contain the items of
 *        \ref crs_Event_t only; otherwise \ref CRS_REQUEST_ERROR and no register is written.
 *
 * \param eventMask [in]: Events to acknowledge (bit mask of \ref crs_Event_t items, e.g.
 *                        \ref CRS_EVENT_ALL)
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Set_EventsClear( crs_EventMask_t eventMask )
{
    crs_RequestState_t    retState    = CRS_REQUEST_ERROR;
    const crs_FlagState_t unknownFlag = Crs_Get_FlagState( eventMask & ~( (crs_EventMask_t)CRS_EVENT_ALL ) );

    if( ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState ) &&
        ( CRS_FLAG_INACTIVE   == unknownFlag               )    )
    {
        (void)Crs_Process_Events( eventMask );

        retState = CRS_REQUEST_OK;
    }
    else
    {
        /* Module is not initialized or the mask holds an item which is not an event */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Sets the interrupt priority.
 *
 * \pre   Module shall be initialized by \ref Crs_Init; otherwise \ref CRS_REQUEST_ERROR. The
 *        priority is validated by the NVIC module.
 *
 * \param irqPrio [in]: Interrupt priority (0 - highest priority)
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Set_IrqPriority( crs_IrqPrio_t irqPrio )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )
    {
        const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_RCC_CRS, irqPrio );

        if( NVIC_REQUEST_OK == nvicState )
        {
            retState = CRS_REQUEST_OK;
        }
        else
        {
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        /* Module is not initialized */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the interrupt priority.
 *
 * \pre   Module shall be initialized by \ref Crs_Init; otherwise \ref CRS_REQUEST_ERROR.
 *
 * \param irqPrio [out]: Pointer to store the interrupt priority. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Get_IrqPriority( crs_IrqPrio_t * const irqPrio )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR        != irqPrio                   ) &&
        ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState )    )
    {
        const nvic_RequestState_t nvicState = Nvic_Get_PeriphIrq_Prio( NVIC_PERIPH_IRQ_RCC_CRS, irqPrio );

        if( NVIC_REQUEST_OK == nvicState )
        {
            retState = CRS_REQUEST_OK;
        }
        else
        {
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Initializes the GPIO pin of the synchronization signal CRS_SYNC.
 *
 * The pin is configured as the alternate function input without pull resistor (the GPIO
 * module activates the port clock). Call it before \ref Crs_Init with
 * \ref CRS_SYNC_SRC_PIN. The function does not depend on the state of the module.
 *
 * \param syncPin [in]: Pin of the synchronization signal, \ref CRS_SYNC_PIN_UNUSED is refused
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if request
 *         was processed without problems. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_InitSyncGpio( crs_SyncPin_t syncPin )
{
    crs_RequestState_t retState  = CRS_REQUEST_ERROR;
    gpio_Config_t      pinConfig = { 0u };

    for( uint32_t pinIdx = 0u; CRS_SYNC_PIN_LUT_SIZE > pinIdx; pinIdx++ )
    {
        if( crs_SyncPinLut[ pinIdx ] == syncPin )
        {
            gpio_RequestState_t gpioState = GPIO_REQUEST_ERROR;

            pinConfig.PortId         = CRS_PIN_DECODE_PORT( syncPin );
            pinConfig.PinId          = CRS_PIN_DECODE_PIN( syncPin );
            pinConfig.PinMode        = GPIO_PIN_MODE_ALTERNATE;
            pinConfig.PinPull        = GPIO_PIN_PULL_NONE;
            pinConfig.PinSpeed       = GPIO_PIN_SPEED_LOW;
            pinConfig.PinOutType     = GPIO_PIN_OUTPUT_PUSHPULL;
            pinConfig.PinAltFunction = CRS_PIN_DECODE_AF( syncPin );

            gpioState = Gpio_Init( &pinConfig );

            if( GPIO_REQUEST_OK == gpioState )
            {
                retState = CRS_REQUEST_OK;
            }
            else
            {
                retState = CRS_REQUEST_ERROR;
            }

            break;
        }
        else
        {
            /* Pin is not in the list */
        }
    }

    return ( retState );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Validates the configuration and converts it to the values of the hardware.
 *
 * Nothing is written to the hardware. All items of the lists, the start trim, the target frequency
 * (inside the trimming coverage of the HSIUSB48) and the synchronization frequency are checked.
 *
 * \param crsConfig  [in]: Pointer to CRS configuration. Must not be CRS_NULL_PTR.
 * \param calcConfig [out]: Pointer to store the reload value and the error limit. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if the configuration is valid.
 *         Otherwise returns \ref CRS_REQUEST_ERROR.
 */
static crs_RequestState_t Crs_Calc_Config( const crs_Config_t * const crsConfig,
                                           crs_CalcConfig_t * const calcConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR != crsConfig  ) &&
        ( CRS_NULL_PTR != calcConfig )    )
    {
        if( ( CRS_SYNC_SRC_CNT       >  crsConfig->SyncSource      ) &&
            ( CRS_SYNC_PRESCALER_CNT >  crsConfig->SyncPrescaler   ) &&
            ( CRS_SYNC_POLARITY_CNT  >  crsConfig->SyncPolarity    ) &&
            ( CRS_TRIMMING_MAX       >= crsConfig->StartTrimming   ) &&
            ( CRS_TARGET_FREQ_MIN_HZ <= crsConfig->TargetFrequency ) &&
            ( CRS_TARGET_FREQ_MAX_HZ >= crsConfig->TargetFrequency ) &&
            ( 0u                     <  crsConfig->SyncFrequency   )    )
        {
            retState = Crs_Calc_Reload( crsConfig->TargetFrequency, crsConfig->SyncFrequency, calcConfig );
        }
        else
        {
            /* Item out of its list or range */
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Calculates the reload value and the error limit.
 *
 * The number of ticks between two events is the target frequency divided by the synchronization
 * frequency (rounded to the nearest value), the reload value is the number of ticks minus one. The
 * error limit is the half of the trimming step in ticks (rounded up). The combination is refused
 * when the reload value does not fit the counter, or is not higher than the range of the
 * synchronization missed detection (128 * limit).
 *
 * \param targetFreq [in]: Target frequency of the oscillator in Hz (not zero)
 * \param syncFreq   [in]: Frequency of the synchronization signal after the prescaler in Hz (not zero)
 * \param calcConfig [out]: Pointer to store the reload value and the error limit. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if the values were calculated.
 *         Otherwise returns \ref CRS_REQUEST_ERROR (output is not changed).
 */
static crs_RequestState_t Crs_Calc_Reload( crs_FreqHz_t targetFreq,
                                           crs_FreqHz_t syncFreq,
                                           crs_CalcConfig_t * const calcConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR != calcConfig ) &&
        ( 0u           <  syncFreq   )    )
    {
        const crs_Ticks_t ticks = ( targetFreq + ( syncFreq / CRS_ROUNDING_DIV ) ) / syncFreq;

        if( ( CRS_TICKS_MIN <= ticks ) &&
            ( CRS_TICKS_MAX >= ticks )    )
        {
            const crs_Ticks_t reload = ticks - CRS_RELOAD_OFFSET;
            const crs_Ticks_t limit  = ( ( ticks * CRS_TRIM_STEP_PPM ) + CRS_ERROR_LIMIT_ROUND_UP ) /
                                       CRS_ERROR_LIMIT_DIV;

            if( ( CRS_REG_ERROR_LIMIT_MAX >= limit                           ) &&
                ( reload                  >  ( CRS_OUTRANGE_FACTOR * limit ) )    )
            {
                calcConfig->Reload     = reload;
                calcConfig->ErrorLimit = limit;

                retState = CRS_REQUEST_OK;
            }
            else
            {
                /* Reload value is not higher than the range of the synchronization missed detection */
                retState = CRS_REQUEST_ERROR;
            }
        }
        else
        {
            /* Reload value does not fit the counter */
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Applies the validated configuration: clock, trimming check, registers.
 *
 * The module is marked initialized after the check that no other driver trims the oscillator,
 * a failure of the following steps deinitializes the module.
 *
 * \param crsConfig  [in]: Pointer to CRS configuration. Must not be CRS_NULL_PTR.
 * \param calcConfig [in]: Pointer to the values of the hardware. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if the module is configured
 *         as required. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
static crs_RequestState_t Crs_Set_Hardware( const crs_Config_t * const crsConfig,
                                            const crs_CalcConfig_t * const calcConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR != crsConfig  ) &&
        ( CRS_NULL_PTR != calcConfig )    )
    {
        /*------------------------- Peripheral clock -------------------------*/
        const rcc_RequestState_t rccState = Rcc_Set_PeriphActive( RCC_PERIPH_CRS );

        if( RCC_REQUEST_OK == rccState )
        {
            /*---- Running trimming (this module, Rcc module) is not changed ----*/
            const crs_FunctionState_t trimmingState = Crs_Reg_Get_TrimmingState();

            if( CRS_FUNCTION_INACTIVE == trimmingState )
            {
                Crs_Reset_RuntimeData();
                crs_RuntimeData.InitState = CRS_FUNCTION_ACTIVE;

                retState = Crs_Set_Registers( crsConfig, calcConfig );

                if( CRS_REQUEST_OK != retState )
                {
                    /* Self-verification failed - interrupt, trimming and clock are deactivated */
                    (void)Crs_Deinit();
                }
                else
                {
                    /* Module is initialized with the required configuration */
                }
            }
            else
            {
                /* The trimming runs, the configuration is write-protected */
                retState = CRS_REQUEST_ERROR;
            }
        }
        else
        {
            /* Peripheral clock can not be activated */
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the configuration of the module: interrupt, registers, callbacks.
 *
 * \param crsConfig  [in]: Pointer to CRS configuration. Must not be CRS_NULL_PTR.
 * \param calcConfig [in]: Pointer to the values of the hardware. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if all register values were
 *         read back. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
static crs_RequestState_t Crs_Set_Registers( const crs_Config_t * const crsConfig,
                                             const crs_CalcConfig_t * const calcConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_NULL_PTR != crsConfig  ) &&
        ( CRS_NULL_PTR != calcConfig )    )
    {
        /*---------------- Interrupt deactivation (reconfiguration) ----------*/
        const nvic_RequestState_t nvicState = Nvic_Set_PeriphIrq_Inactive( NVIC_PERIPH_IRQ_RCC_CRS );

        if( NVIC_REQUEST_OK == nvicState )
        {
            retState = Crs_Reg_Set_IrqMask( CRS_IRQ_NONE );
        }
        else
        {
            /* Interrupt can not be deactivated */
            retState = CRS_REQUEST_ERROR;
        }

        /*---------------- Synchronization and error limit -------------------*/
        if( CRS_REQUEST_OK == retState )
        {
            retState = Crs_Reg_Set_Config( crsConfig->SyncSource,
                                           crsConfig->SyncPrescaler,
                                           crsConfig->SyncPolarity,
                                           calcConfig->ErrorLimit,
                                           calcConfig->Reload );
        }
        else
        {
            /* Previous step failed */
        }

        /*-------------------------- Start trim ------------------------------*/
        if( CRS_REQUEST_OK == retState )
        {
            retState = Crs_Reg_Set_Trimming( crsConfig->StartTrimming );
        }
        else
        {
            /* Previous step failed */
        }

        /*------------- Callbacks, interrupt configuration and activation ----*/
        if( CRS_REQUEST_OK == retState )
        {
            Crs_Reg_Clear_Events( CRS_EVENT_ALL );

            crs_RuntimeData.ErrorLimit = calcConfig->ErrorLimit;
            crs_RuntimeData.IrqMask    = Crs_Get_IrqMask( crsConfig );

            retState = Crs_Set_IsrConfig( crsConfig );
        }
        else
        {
            /* Previous step failed */
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Configures and activates the interrupt when at least one callback is configured.
 *
 * \param crsConfig [in]: Pointer to CRS configuration. Must not be CRS_NULL_PTR.
 *
 * \return Function processing state. Returns \ref CRS_REQUEST_OK if the interrupt is not used or
 *         is active. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
static crs_RequestState_t Crs_Set_IsrConfig( const crs_Config_t * const crsConfig )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( CRS_NULL_PTR != crsConfig )
    {
        if( CRS_IRQ_NONE != crs_RuntimeData.IrqMask )
        {
            nvic_RequestState_t nvicState = NVIC_REQUEST_ERROR;

            crs_RuntimeData.ExpectedSyncIsr = crsConfig->ExpectedSyncIsr;
            crs_RuntimeData.SyncOkIsr       = crsConfig->SyncOkIsr;
            crs_RuntimeData.SyncWarningIsr  = crsConfig->SyncWarningIsr;
            crs_RuntimeData.ErrorIsr        = crsConfig->ErrorIsr;

            nvicState = Nvic_Set_PeriphIrq_Handler( NVIC_PERIPH_IRQ_RCC_CRS, Crs_IsrHandler );

            if( NVIC_REQUEST_OK == nvicState )
            {
                nvicState = Nvic_Set_PeriphIrq_Prio( NVIC_PERIPH_IRQ_RCC_CRS, crsConfig->IrqPriority );
            }
            else
            {
                /* Handler configuration failed */
            }

            if( NVIC_REQUEST_OK == nvicState )
            {
                retState = Crs_Reg_Set_IrqMask( crs_RuntimeData.IrqMask );
            }
            else
            {
                /* Previous step failed */
                retState = CRS_REQUEST_ERROR;
            }

            if( CRS_REQUEST_OK == retState )
            {
                nvicState = Nvic_Set_PeriphIrq_Active( NVIC_PERIPH_IRQ_RCC_CRS );

                if( NVIC_REQUEST_OK != nvicState )
                {
                    retState = CRS_REQUEST_ERROR;
                }
                else
                {
                    /* Interrupt is active */
                }
            }
            else
            {
                /* Previous step failed */
            }
        }
        else
        {
            /* No callback, the interrupt is not used */
            retState = CRS_REQUEST_OK;
        }
    }
    else
    {
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Sets the runtime data of the module to the state after the reset.
 */
static void Crs_Reset_RuntimeData( void )
{
    crs_RuntimeData.InitState       = CRS_FUNCTION_INACTIVE;
    crs_RuntimeData.TrimState       = CRS_FUNCTION_INACTIVE;
    crs_RuntimeData.SyncState       = CRS_SYNC_OFF;
    crs_RuntimeData.ErrorLimit      = 0u;
    crs_RuntimeData.IrqMask         = CRS_IRQ_NONE;
    crs_RuntimeData.ExpectedSyncIsr = CRS_NULL_PTR;
    crs_RuntimeData.SyncOkIsr       = CRS_NULL_PTR;
    crs_RuntimeData.SyncWarningIsr  = CRS_NULL_PTR;
    crs_RuntimeData.ErrorIsr        = CRS_NULL_PTR;
}


/**
 * \brief Returns the interrupt sources of the configured callbacks.
 *
 * \param crsConfig [in]: Pointer to CRS configuration. Must not be CRS_NULL_PTR.
 *
 * \return Bit mask of \ref crs_Irq_t items, \ref CRS_IRQ_NONE if no callback is configured.
 */
static crs_IrqMask_t Crs_Get_IrqMask( const crs_Config_t * const crsConfig )
{
    crs_IrqMask_t irqMask = CRS_IRQ_NONE;

    if( CRS_NULL_PTR != crsConfig )
    {
        if( CRS_NULL_PTR != crsConfig->SyncOkIsr )
        {
            irqMask |= (crs_IrqMask_t)CRS_IRQ_SYNC_OK;
        }
        else
        {
            /* Synchronization OK interrupt is not used */
        }

        if( CRS_NULL_PTR != crsConfig->SyncWarningIsr )
        {
            irqMask |= (crs_IrqMask_t)CRS_IRQ_SYNC_WARNING;
        }
        else
        {
            /* Synchronization warning interrupt is not used */
        }

        if( CRS_NULL_PTR != crsConfig->ErrorIsr )
        {
            irqMask |= (crs_IrqMask_t)CRS_IRQ_ERROR;
        }
        else
        {
            /* Error interrupt is not used */
        }

        if( CRS_NULL_PTR != crsConfig->ExpectedSyncIsr )
        {
            irqMask |= (crs_IrqMask_t)CRS_IRQ_EXPECTED_SYNC;
        }
        else
        {
            /* Expected synchronization interrupt is not used */
        }
    }
    else
    {
        /* No configuration, no interrupt */
    }

    return ( irqMask );
}


/**
 * \brief Returns the events served by the interrupt handler (the interrupt is enabled).
 *
 * \param irqMask [in]: Enabled interrupt sources (bit mask of \ref crs_Irq_t)
 *
 * \return Bit mask of \ref crs_Event_t items.
 */
static crs_EventMask_t Crs_Get_IrqEvents( crs_IrqMask_t irqMask )
{
    crs_EventMask_t       irqEvents    = CRS_EVENT_NONE;
    const crs_FlagState_t okFlag       = Crs_Get_FlagState( irqMask & (crs_IrqMask_t)CRS_IRQ_SYNC_OK );
    const crs_FlagState_t warningFlag  = Crs_Get_FlagState( irqMask & (crs_IrqMask_t)CRS_IRQ_SYNC_WARNING );
    const crs_FlagState_t errorFlag    = Crs_Get_FlagState( irqMask & (crs_IrqMask_t)CRS_IRQ_ERROR );
    const crs_FlagState_t expectedFlag = Crs_Get_FlagState( irqMask & (crs_IrqMask_t)CRS_IRQ_EXPECTED_SYNC );

    if( CRS_FLAG_ACTIVE == okFlag )
    {
        irqEvents |= (crs_EventMask_t)CRS_EVENT_SYNC_OK;
    }
    else
    {
        /* Synchronization OK interrupt is not enabled */
    }

    if( CRS_FLAG_ACTIVE == warningFlag )
    {
        irqEvents |= (crs_EventMask_t)CRS_EVENT_SYNC_WARNING;
    }
    else
    {
        /* Synchronization warning interrupt is not enabled */
    }

    if( CRS_FLAG_ACTIVE == errorFlag )
    {
        irqEvents |= (crs_EventMask_t)CRS_EVENT_ERROR_ANY;
    }
    else
    {
        /* Error interrupt is not enabled */
    }

    if( CRS_FLAG_ACTIVE == expectedFlag )
    {
        irqEvents |= (crs_EventMask_t)CRS_EVENT_EXPECTED_SYNC;
    }
    else
    {
        /* Expected synchronization interrupt is not enabled */
    }

    return ( irqEvents );
}


/**
 * \brief Converts the error events to the error mask of the callback.
 *
 * \param events [in]: Events (bit mask of \ref crs_Event_t)
 *
 * \return Bit mask of \ref crs_Error_t items.
 */
static crs_Error_t Crs_Get_ErrorMask( crs_EventMask_t events )
{
    uint32_t              errorMask      = CRS_ERROR_NONE;
    const crs_FlagState_t trimLimitFlag  = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_TRIM_LIMIT );
    const crs_FlagState_t syncMissedFlag = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_SYNC_MISSED );
    const crs_FlagState_t outOfRangeFlag = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_SYNC_OUT_OF_RANGE );

    if( CRS_FLAG_ACTIVE == trimLimitFlag )
    {
        errorMask |= (uint32_t)CRS_ERROR_TRIM_LIMIT;
    }
    else
    {
        /* Trim is not at its limit */
    }

    if( CRS_FLAG_ACTIVE == syncMissedFlag )
    {
        errorMask |= (uint32_t)CRS_ERROR_SYNC_MISSED;
    }
    else
    {
        /* Synchronization event was not missed */
    }

    if( CRS_FLAG_ACTIVE == outOfRangeFlag )
    {
        errorMask |= (uint32_t)CRS_ERROR_SYNC_OUT_OF_RANGE;
    }
    else
    {
        /* Synchronization event arrived inside the range */
    }

    return ( (crs_Error_t)errorMask );
}


/**
 * \brief Evaluates the state of the event with the error below the warning limit.
 *
 * \return \ref CRS_SYNC_OK if the captured error is below the error limit (the trim is optimal),
 *         otherwise \ref CRS_SYNC_TRIMMING (one more trimming step is needed).
 */
static crs_SyncState_t Crs_Get_OkState( void )
{
    crs_SyncState_t       syncState  = CRS_SYNC_TRIMMING;
    const crs_FreqError_t freqError  = Crs_Reg_Get_FreqError();
    const crs_Ticks_t     errorLimit = crs_RuntimeData.ErrorLimit;

    if( errorLimit > freqError.Ticks )
    {
        syncState = CRS_SYNC_OK;
    }
    else
    {
        syncState = CRS_SYNC_TRIMMING;
    }

    return ( syncState );
}


/**
 * \brief Evaluates the events: updates the synchronization state and acknowledges the flags.
 *
 * The error events have the highest priority, then the warning and the OK event. The expected
 * synchronization does not change the state. The state is updated while the trimming runs only.
 * It is the only place which updates the stored state from the events, it is used by the
 * interrupt handler, by \ref Crs_Poll_Events (\ref Crs_Task) and by \ref Crs_Set_EventsClear.
 * Only the pending events which are listed in the mask are acknowledged.
 *
 * \note  Hardware limit: the status register is read first and the flags are acknowledged afterwards
 *        (write of CRS_ICR). When an error event is pending at the read, the acknowledge bit ERRC clears
 *        all three error flags (TRIMOVF, SYNCMISS, SYNCERR) in one write. A further error event which
 *        arrives between the read and this write is therefore acknowledged without evaluation: it is
 *        neither reported in the error mask of the callback nor stored (while the trimming runs the
 *        stored state is \ref CRS_SYNC_ERROR already because of the earlier error event). The hardware
 *        has no separate acknowledge bit per error flag, so the module cannot avoid it.
 *
 * \param ackEvents [in]: Events which the caller acknowledges (bit mask of \ref crs_Event_t)
 *
 * \return Events read from the hardware (bit mask of \ref crs_Event_t).
 */
static crs_EventMask_t Crs_Process_Events( crs_EventMask_t ackEvents )
{
    const crs_EventMask_t events      = Crs_Reg_Get_Events();
    const crs_FlagState_t errorFlag   = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_ERROR_ANY );
    const crs_FlagState_t warningFlag = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_SYNC_WARNING );
    const crs_FlagState_t okFlag      = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_SYNC_OK );

    if( CRS_FUNCTION_ACTIVE == crs_RuntimeData.TrimState )
    {
        if( CRS_FLAG_ACTIVE == errorFlag )
        {
            crs_RuntimeData.SyncState = CRS_SYNC_ERROR;
        }
        else if( CRS_FLAG_ACTIVE == warningFlag )
        {
            crs_RuntimeData.SyncState = CRS_SYNC_WARNING;
        }
        else if( CRS_FLAG_ACTIVE == okFlag )
        {
            crs_RuntimeData.SyncState = Crs_Get_OkState();
        }
        else
        {
            /* No event changing the state */
        }
    }
    else
    {
        /* Trimming is stopped, the state is not changed */
    }

    Crs_Reg_Clear_Events( events & ackEvents );

    return ( events );
}


/**
 * \brief Evaluates the events by polling (the events served by the interrupt are left to it).
 *
 * Updates the stored state from all pending events and acknowledges the events without enabled
 * interrupt, while the module is initialized and the trimming runs. It is called by
 * \ref Crs_Task only, no getter calls it.
 */
static void Crs_Poll_Events( void )
{
    if( ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.InitState ) &&
        ( CRS_FUNCTION_ACTIVE == crs_RuntimeData.TrimState )    )
    {
        const crs_EventMask_t irqEvents = Crs_Get_IrqEvents( crs_RuntimeData.IrqMask );

        (void)Crs_Process_Events( (crs_EventMask_t)CRS_EVENT_ALL & ~irqEvents );
    }
    else
    {
        /* Module is not initialized or the trimming is stopped */
    }
}

/* =========================== INTERRUPT HANDLERS =========================== */

/**
 * \brief CRS interrupt handler.
 *
 * Evaluates the events, acknowledges all flags and calls the callbacks of the signaled events.
 */
static void Crs_IsrHandler( void )
{
    const crs_EventMask_t events       = Crs_Process_Events( (crs_EventMask_t)CRS_EVENT_ALL );
    const crs_FlagState_t expectedFlag = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_EXPECTED_SYNC );
    const crs_FlagState_t okFlag       = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_SYNC_OK );
    const crs_FlagState_t warningFlag  = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_SYNC_WARNING );
    const crs_FlagState_t errorFlag    = Crs_Get_FlagState( events & (crs_EventMask_t)CRS_EVENT_ERROR_ANY );

    if( CRS_FLAG_ACTIVE == expectedFlag )
    {
        if( CRS_NULL_PTR != crs_RuntimeData.ExpectedSyncIsr )
        {
            crs_RuntimeData.ExpectedSyncIsr();
        }
        else
        {
            /* Callback is not configured */
        }
    }
    else
    {
        /* Expected synchronization is not signaled */
    }

    if( CRS_FLAG_ACTIVE == okFlag )
    {
        if( CRS_NULL_PTR != crs_RuntimeData.SyncOkIsr )
        {
            crs_RuntimeData.SyncOkIsr();
        }
        else
        {
            /* Callback is not configured */
        }
    }
    else
    {
        /* Synchronization OK is not signaled */
    }

    if( CRS_FLAG_ACTIVE == warningFlag )
    {
        if( CRS_NULL_PTR != crs_RuntimeData.SyncWarningIsr )
        {
            crs_RuntimeData.SyncWarningIsr();
        }
        else
        {
            /* Callback is not configured */
        }
    }
    else
    {
        /* Synchronization warning is not signaled */
    }

    if( CRS_FLAG_ACTIVE == errorFlag )
    {
        if( CRS_NULL_PTR != crs_RuntimeData.ErrorIsr )
        {
            crs_RuntimeData.ErrorIsr( Crs_Get_ErrorMask( events ) );
        }
        else
        {
            /* Callback is not configured */
        }
    }
    else
    {
        /* No error is signaled */
    }
}

/* ================================ TASKS =================================== */

#else /* CRS */

/* ========================= EXPORTED FUNCTIONS ============================= */

/** Value of major version of SW module */
#define CRS_MAJOR_VERSION               ( 0u )

/** Value of minor version of SW module */
#define CRS_MINOR_VERSION               ( 1u )

/** Value of patch version of SW module */
#define CRS_PATCH_VERSION               ( 0u )

/**
 * \brief Returns module SW version
 *
 * \return Module SW version
 */
crs_ModuleVersion_t Crs_Get_ModuleVersion( void )
{
    crs_ModuleVersion_t retVersion;

    retVersion.Major = CRS_MAJOR_VERSION;
    retVersion.Minor = CRS_MINOR_VERSION;
    retVersion.Patch = CRS_PATCH_VERSION;

    return (retVersion);
}


/**
 * \brief The device has no CRS, the initialization is refused.
 *
 * \param crsConfig [in]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Init( const crs_Config_t * const crsConfig )
{
    (void)crsConfig;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, nothing to deinitialize.
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Deinit( void )
{
    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the task does nothing.
 */
void Crs_Task( void )
{
    return;
}


/**
 * \brief The device has no CRS, the default configuration is not provided.
 *
 * \param crsConfig [out]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Get_DefaultConfig( crs_Config_t * const crsConfig )
{
    (void)crsConfig;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the trimming cannot be started.
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Set_AutoTrimActive( void )
{
    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the trimming cannot be stopped.
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Set_AutoTrimInactive( void )
{
    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the trim cannot be written.
 *
 * \param trimming [in]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Set_Trimming( crs_Trimming_t trimming )
{
    (void)trimming;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the trim cannot be read.
 *
 * \param trimming [out]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Get_Trimming( crs_Trimming_t * const trimming )
{
    (void)trimming;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the software synchronization cannot be generated.
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Set_SoftwareSync( void )
{
    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the synchronization state is not available.
 *
 * \param syncState [out]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Get_SyncState( crs_SyncState_t * const syncState )
{
    (void)syncState;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, the frequency error is not available.
 *
 * \param frequencyError [out]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Get_FrequencyError( crs_FreqError_t * const frequencyError )
{
    (void)frequencyError;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, there are no events to acknowledge.
 *
 * \param eventMask [in]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Set_EventsClear( crs_EventMask_t eventMask )
{
    (void)eventMask;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, there is no interrupt to configure.
 *
 * \param irqPrio [in]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Set_IrqPriority( crs_IrqPrio_t irqPrio )
{
    (void)irqPrio;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, there is no interrupt priority to read.
 *
 * \param irqPrio [out]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_Get_IrqPriority( crs_IrqPrio_t * const irqPrio )
{
    (void)irqPrio;

    return ( CRS_REQUEST_ERROR );
}


/**
 * \brief The device has no CRS, there is no CRS_SYNC pin.
 *
 * \param syncPin [in]: Not used
 *
 * \return \ref CRS_REQUEST_ERROR
 */
crs_RequestState_t Crs_InitSyncGpio( crs_SyncPin_t syncPin )
{
    (void)syncPin;

    return ( CRS_REQUEST_ERROR );
}

#endif /* CRS */
