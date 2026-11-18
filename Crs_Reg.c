/**
 * \author Mr.Nobody
 * \file Crs_Reg.c
 * \ingroup Crs
 * \brief Crs module Reg component functionality.
 *
 * Register access of the module: generic accessors (bounds checked register ID)
 * and the register protocols of the clock recovery system. The registers are written
 * only here, the masks come from the CMSIS device header.
 *
 * Properties of the registers, which the protocols respect (RM0433, RM0399, RM0455,
 * RM0468, RM0477 - CRS chapter):
 * - CRS_CFGR is write-protected while CRS_CR.CEN (frequency error counter) is set.
 * - CRS_CR.TRIM is read-only while CRS_CR.AUTOTRIMEN is set (controlled by the hardware).
 * - CRS_CR.SWSYNC is set by software and cleared by the hardware.
 * - The flags of CRS_ISR are set by the hardware and cleared by writing 1 to the bit of CRS_ICR,
 *   CRS_ICR.ERRC clears all three error flags (TRIMOVF, SYNCMISS, SYNCERR) and the flag ERRF.
 * - CRS_ISR.FECAP and FEDIR hold the frequency error captured at the last synchronization event.
 *
 */
/* ============================== INCLUDES ================================== */
#include "Crs_Reg.h"                        /* Self include                   */
#include "Crs_Types.h"                      /* Module types definitions       */
#include "Stm32.h"                          /* CRS registers definition       */
/* ============================== TYPEDEFS ================================== */

/** \brief Structure type used to store physical address of CRS registers.
 * This array is used to reduce size of configuration array. With this style
 * the registers are referenced through enumeration.
 *
 */
typedef struct
{
    crs_RegId_t         RegId;   /**< Peripheral register ID      */
    volatile uint32_t * RegAddr; /**< Peripheral register address */
}   crs_RegList_t;


/** \brief Assignment of the status flag of the hardware to the event of the module */
typedef struct
{
    uint32_t    FlagMask; /**< Flag of the CRS_ISR register */
    crs_Event_t Event;    /**< Event of the module          */
}   crs_EventFlagItem_t;


/** \brief Assignment of the events of the module to the clear bit of the hardware */
typedef struct
{
    uint32_t EventMask; /**< Events cleared by the bit (bit mask of \ref crs_Event_t) */
    uint32_t ClearMask; /**< Bit of the CRS_ICR register                              */
}   crs_EventClearItem_t;


/** \brief Assignment of the interrupt source of the module to the enable bit of the hardware */
typedef struct
{
    crs_Irq_t IrqSource;  /**< Interrupt source of the module   */
    uint32_t  EnableMask; /**< Enable bit of the CRS_CR register */
}   crs_IrqEnableItem_t;

/* ======================== FORWARD DECLARATIONS ============================ */

static crs_RequestState_t   Crs_Reg_Wait_RegVal     ( crs_RegId_t regId, uint32_t regMask, uint32_t regValue );

/* ========================== SYMBOLIC CONSTANTS ============================ */

/** \brief Count of read-back iterations of a written register value */
#define CRS_REG_READBACK_TIMEOUT_RAW    ( 0x1000u )

/** \brief Bits of CRS_CR which start the trimming (automatic trimming and frequency error counter) */
#define CRS_REG_CR_TRIMMING_MASK        ( CRS_CR_AUTOTRIMEN | CRS_CR_CEN )

/** \brief Interrupt enable bits of CRS_CR */
#define CRS_REG_CR_IRQ_MASK             ( CRS_CR_SYNCOKIE | CRS_CR_SYNCWARNIE | CRS_CR_ERRIE | CRS_CR_ESYNCIE )

/** \brief Fields of CRS_CFGR written by the configuration */
#define CRS_REG_CFGR_CONFIG_MASK        ( CRS_CFGR_SYNCPOL | CRS_CFGR_SYNCSRC | CRS_CFGR_SYNCDIV | \
                                          CRS_CFGR_FELIM   | CRS_CFGR_RELOAD )

/** \brief Flags of CRS_ISR reported as events */
#define CRS_REG_ISR_EVENT_MASK          ( CRS_ISR_SYNCOKF | CRS_ISR_SYNCWARNF | CRS_ISR_ESYNCF | \
                                          CRS_ISR_TRIMOVF | CRS_ISR_SYNCMISS | CRS_ISR_SYNCERR )

/** \brief Clear bits of CRS_ICR for all flags */
#define CRS_REG_ICR_ALL_MASK            ( CRS_ICR_SYNCOKC | CRS_ICR_SYNCWARNC | CRS_ICR_ERRC | CRS_ICR_ESYNCC )

/** \brief Synchronization source register value of the CRS_SYNC pin (selection 0) */
#define CRS_REG_SYNCSRC_PIN             ( 0u )

/** \brief Synchronization divider register value of the divider 1 (selection 0) */
#define CRS_REG_SYNCDIV_1               ( 0u )

/** \brief Synchronization polarity register value of the rising edge (selection 0) */
#define CRS_REG_SYNCPOL_RISING          ( 0u )

/* =============================== MACROS =================================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* =========================== LOCAL VARIABLES ============================== */

/** \brief CRS registers configuration structure
 *
 * This structure is used to store addresses of CRS registers.
 * It is used to reduce code size while referring to CRS registers.
 */
static const crs_RegList_t              crs_RegList[] =
{
    { .RegId = CRS_REG_CR   , .RegAddr = &(CRS->CR  ) }, /**< CRS control register              */
    { .RegId = CRS_REG_CFGR , .RegAddr = &(CRS->CFGR) }, /**< CRS configuration register        */
    { .RegId = CRS_REG_ISR  , .RegAddr = &(CRS->ISR ) }, /**< CRS interrupt and status register */
    { .RegId = CRS_REG_ICR  , .RegAddr = &(CRS->ICR ) }, /**< CRS interrupt flag clear register */
};

_Static_assert( (sizeof(crs_RegList) / sizeof(crs_RegList_t)) == CRS_REG_CNT,
                "Crs_Reg: crs_RegList has incorrect size." );


/** \brief Values of the SYNCSRC field, indexed by \ref crs_SyncSource_t */
static const uint32_t crs_SyncSourceLut[] =
{
    CRS_CFGR_SYNCSRC_1,                         /**< \ref CRS_SYNC_SRC_USB_SOF    - selection 2 */
    CRS_CFGR_SYNCSRC_0,                         /**< \ref CRS_SYNC_SRC_LSE        - selection 1 */
    CRS_REG_SYNCSRC_PIN,                        /**< \ref CRS_SYNC_SRC_PIN        - selection 0 */
#if defined(STM32H7RS)
    ( CRS_CFGR_SYNCSRC_1 | CRS_CFGR_SYNCSRC_0 ),/**< \ref CRS_SYNC_SRC_USB_HS_SOF - selection 3 */
#elif defined(USB2_OTG_FS)
    ( CRS_CFGR_SYNCSRC_1 | CRS_CFGR_SYNCSRC_0 ),/**< \ref CRS_SYNC_SRC_USB2_SOF   - selection 3 */
#endif /* STM32H7RS */
};

_Static_assert( CRS_SYNC_SRC_CNT == ( sizeof( crs_SyncSourceLut ) / sizeof( crs_SyncSourceLut[ 0u ] ) ),
                "Crs_Reg: crs_SyncSourceLut has incorrect size." );


/** \brief Values of the SYNCDIV field, indexed by \ref crs_SyncPrescaler_t */
static const uint32_t crs_SyncPrescalerLut[] =
{
    CRS_REG_SYNCDIV_1,                                                          /**< \ref CRS_SYNC_PRESCALER_DIV_1   */
    CRS_CFGR_SYNCDIV_0,                                                         /**< \ref CRS_SYNC_PRESCALER_DIV_2   */
    CRS_CFGR_SYNCDIV_1,                                                         /**< \ref CRS_SYNC_PRESCALER_DIV_4   */
    ( CRS_CFGR_SYNCDIV_1 | CRS_CFGR_SYNCDIV_0 ),                                /**< \ref CRS_SYNC_PRESCALER_DIV_8   */
    CRS_CFGR_SYNCDIV_2,                                                         /**< \ref CRS_SYNC_PRESCALER_DIV_16  */
    ( CRS_CFGR_SYNCDIV_2 | CRS_CFGR_SYNCDIV_0 ),                                /**< \ref CRS_SYNC_PRESCALER_DIV_32  */
    ( CRS_CFGR_SYNCDIV_2 | CRS_CFGR_SYNCDIV_1 ),                                /**< \ref CRS_SYNC_PRESCALER_DIV_64  */
    CRS_CFGR_SYNCDIV,                                                           /**< \ref CRS_SYNC_PRESCALER_DIV_128 */
};

_Static_assert( CRS_SYNC_PRESCALER_CNT == ( sizeof( crs_SyncPrescalerLut ) / sizeof( crs_SyncPrescalerLut[ 0u ] ) ),
                "Crs_Reg: crs_SyncPrescalerLut has incorrect size." );


/** \brief Values of the SYNCPOL bit, indexed by \ref crs_SyncPolarity_t */
static const uint32_t crs_SyncPolarityLut[] =
{
    CRS_REG_SYNCPOL_RISING,                     /**< \ref CRS_SYNC_POLARITY_RISING  */
    CRS_CFGR_SYNCPOL,                           /**< \ref CRS_SYNC_POLARITY_FALLING */
};

_Static_assert( CRS_SYNC_POLARITY_CNT == ( sizeof( crs_SyncPolarityLut ) / sizeof( crs_SyncPolarityLut[ 0u ] ) ),
                "Crs_Reg: crs_SyncPolarityLut has incorrect size." );


/** \brief Status flags of the hardware and the events of the module */
static const crs_EventFlagItem_t        crs_EventFlagLut[] =
{
    { .FlagMask = CRS_ISR_SYNCOKF  , .Event = CRS_EVENT_SYNC_OK           }, /**< SYNCOKF  */
    { .FlagMask = CRS_ISR_SYNCWARNF, .Event = CRS_EVENT_SYNC_WARNING      }, /**< SYNCWARNF */
    { .FlagMask = CRS_ISR_ESYNCF   , .Event = CRS_EVENT_EXPECTED_SYNC     }, /**< ESYNCF   */
    { .FlagMask = CRS_ISR_TRIMOVF  , .Event = CRS_EVENT_TRIM_LIMIT        }, /**< TRIMOVF  */
    { .FlagMask = CRS_ISR_SYNCMISS , .Event = CRS_EVENT_SYNC_MISSED       }, /**< SYNCMISS */
    { .FlagMask = CRS_ISR_SYNCERR  , .Event = CRS_EVENT_SYNC_OUT_OF_RANGE }, /**< SYNCERR  */
};

/** \brief Count of status flags reported as events */
#define CRS_REG_EVENT_FLAG_CNT          ( sizeof( crs_EventFlagLut ) / sizeof( crs_EventFlagLut[ 0u ] ) )


/** \brief Events of the module and the clear bits of the hardware */
static const crs_EventClearItem_t       crs_EventClearLut[] =
{
    { .EventMask = CRS_EVENT_SYNC_OK       , .ClearMask = CRS_ICR_SYNCOKC   }, /**< SYNCOKC   */
    { .EventMask = CRS_EVENT_SYNC_WARNING  , .ClearMask = CRS_ICR_SYNCWARNC }, /**< SYNCWARNC */
    { .EventMask = CRS_EVENT_EXPECTED_SYNC , .ClearMask = CRS_ICR_ESYNCC    }, /**< ESYNCC    */
    { .EventMask = CRS_EVENT_ERROR_ANY     , .ClearMask = CRS_ICR_ERRC      }, /**< ERRC      */
};

/** \brief Count of clear bits */
#define CRS_REG_EVENT_CLEAR_CNT         ( sizeof( crs_EventClearLut ) / sizeof( crs_EventClearLut[ 0u ] ) )


/** \brief Interrupt sources of the module and the enable bits of the hardware */
static const crs_IrqEnableItem_t        crs_IrqEnableLut[] =
{
    { .IrqSource = CRS_IRQ_SYNC_OK      , .EnableMask = CRS_CR_SYNCOKIE   }, /**< SYNCOKIE   */
    { .IrqSource = CRS_IRQ_SYNC_WARNING , .EnableMask = CRS_CR_SYNCWARNIE }, /**< SYNCWARNIE */
    { .IrqSource = CRS_IRQ_ERROR        , .EnableMask = CRS_CR_ERRIE      }, /**< ERRIE      */
    { .IrqSource = CRS_IRQ_EXPECTED_SYNC, .EnableMask = CRS_CR_ESYNCIE    }, /**< ESYNCIE    */
};

/** \brief Count of interrupt enable bits */
#define CRS_REG_IRQ_ENABLE_CNT          ( sizeof( crs_IrqEnableLut ) / sizeof( crs_IrqEnableLut[ 0u ] ) )


/* The limits of the module are the widths of the register fields */
_Static_assert( CRS_TRIMMING_MAX == ( CRS_CR_TRIM >> CRS_CR_TRIM_Pos ),
                "Crs_Reg: CRS_TRIMMING_MAX does not match the TRIM field." );

_Static_assert( CRS_REG_RELOAD_MAX == ( CRS_CFGR_RELOAD >> CRS_CFGR_RELOAD_Pos ),
                "Crs_Reg: CRS_REG_RELOAD_MAX does not match the RELOAD field." );

_Static_assert( CRS_REG_ERROR_LIMIT_MAX == ( CRS_CFGR_FELIM >> CRS_CFGR_FELIM_Pos ),
                "Crs_Reg: CRS_REG_ERROR_LIMIT_MAX does not match the FELIM field." );

/* ========================= EXPORTED FUNCTIONS ============================= */

/**
 * \brief Sets the register bit with given mask.
 *
 * \param regId   [in]: CRS register ID
 * \param bitMask [in]: Mask to apply to the register
 */
void Crs_Set_RegBit( crs_RegId_t regId, uint32_t bitMask )
{
    if( CRS_REG_CNT > regId )
    {
        *crs_RegList[regId].RegAddr |= bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Resets the register bit with given mask.
 *
 * \param regId   [in]: CRS register ID
 * \param bitMask [in]: Mask to apply to the register
 */
void Crs_Reset_RegBit( crs_RegId_t regId, uint32_t bitMask )
{
    if( CRS_REG_CNT > regId )
    {
        *crs_RegList[regId].RegAddr &= ~bitMask;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register bit value with given mask.
 *
 * \param regId   [in]: CRS register ID
 * \param bitMask [in]: Mask to apply to the register
 * \return Register bit value with applied mask, 0 for invalid register ID
 */
uint32_t Crs_Get_RegBit( crs_RegId_t regId, uint32_t bitMask )
{
    uint32_t retValue = 0u;

    if( CRS_REG_CNT > regId )
    {
        retValue = ( *crs_RegList[regId].RegAddr & bitMask );
    }
    else
    {
        /* Invalid register ID, zero is returned */
        retValue = 0u;
    }

    return ( retValue );
}


/**
 * \brief Updates the register value with given mask and value.
 *
 * \param regId    [in]: CRS register ID
 * \param regMask  [in]: Mask to apply to the register
 * \param regValue [in]: Value to set in the register
 */
void Crs_Set_RegVal( crs_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    if( CRS_REG_CNT > regId )
    {
        /* Set the register value with mask */
        *crs_RegList[regId].RegAddr = ( ( *crs_RegList[regId].RegAddr & ~regMask ) |
                                        ( regValue & regMask ) );
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Gets the register value with given mask.
 *
 * \param regId   [in]: CRS register ID
 * \param regMask [in]: Mask to apply to the register
 * \return Register value with applied mask, 0 for invalid register ID
 */
uint32_t Crs_Get_RegVal( crs_RegId_t regId, uint32_t regMask )
{
    uint32_t retValue = 0u;

    if( CRS_REG_CNT > regId )
    {
        /* Get the register value with mask */
        retValue = ( *crs_RegList[regId].RegAddr & regMask );
    }
    else
    {
        /* Invalid register ID, zero is returned */
        retValue = 0u;
    }

    return ( retValue );
}


/**
 * \brief Writes the whole register (no read-modify-write).
 *
 * Used for the registers with the write-1-to-clear bits (CRS_ICR), where the read
 * value must not be written back.
 *
 * \param regId    [in]: CRS register ID
 * \param regValue [in]: Value to write to the register
 */
void Crs_Write_RegVal( crs_RegId_t regId, uint32_t regValue )
{
    if( CRS_REG_CNT > regId )
    {
        *crs_RegList[regId].RegAddr = regValue;
    }
    else
    {
        /* Invalid register ID, no action required */
    }
}


/**
 * \brief Converts the masked bits of a flag (a register flag or an item of a bit mask) to the flag state.
 *
 * \param flagBits [in]: Bits of the flag already masked, e.g. the result of \ref Crs_Get_RegBit
 *
 * \return \ref CRS_FLAG_ACTIVE if at least one bit is set, otherwise \ref CRS_FLAG_INACTIVE.
 */
crs_FlagState_t Crs_Get_FlagState( uint32_t flagBits )
{
    crs_FlagState_t retState = CRS_FLAG_INACTIVE;

    if( 0u != flagBits )
    {
        retState = CRS_FLAG_ACTIVE;
    }
    else
    {
        retState = CRS_FLAG_INACTIVE;
    }

    return ( retState );
}


/**
 * \brief Writes the synchronization configuration and verifies it by read-back.
 *
 * The configuration register is write-protected while the frequency error counter runs
 * (CRS_CR.CEN), the configuration is therefore refused then and nothing is written.
 *
 * \param syncSource    [in]: Synchronization source
 * \param syncPrescaler [in]: Division of the synchronization signal
 * \param syncPolarity  [in]: Active edge of the synchronization signal
 * \param errorLimit    [in]: Frequency error limit (FELIM), at most \ref CRS_REG_ERROR_LIMIT_MAX
 * \param reload        [in]: Reload value of the counter (RELOAD), at most \ref CRS_REG_RELOAD_MAX
 *
 * \return Returns \ref CRS_REQUEST_OK if the values read back within the timeout.
 *         Returns \ref CRS_REQUEST_ERROR for a value out of its field, for the running
 *         counter (nothing is written) or when the read-back does not match.
 */
crs_RequestState_t Crs_Reg_Set_Config( crs_SyncSource_t syncSource,
                                       crs_SyncPrescaler_t syncPrescaler,
                                       crs_SyncPolarity_t syncPolarity,
                                       uint32_t errorLimit,
                                       uint32_t reload )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( ( CRS_SYNC_SRC_CNT        >  syncSource    ) &&
        ( CRS_SYNC_PRESCALER_CNT  >  syncPrescaler ) &&
        ( CRS_SYNC_POLARITY_CNT   >  syncPolarity  ) &&
        ( CRS_REG_ERROR_LIMIT_MAX >= errorLimit    ) &&
        ( CRS_REG_RELOAD_MAX      >= reload        )    )
    {
        const crs_FlagState_t counterFlag = Crs_Get_FlagState( Crs_Get_RegBit( CRS_REG_CR, CRS_CR_CEN ) );

        if( CRS_FLAG_INACTIVE == counterFlag )
        {
            const uint32_t cfgValue = ( crs_SyncSourceLut[ syncSource ]       |
                                        crs_SyncPrescalerLut[ syncPrescaler ] |
                                        crs_SyncPolarityLut[ syncPolarity ]   |
                                        ( errorLimit << CRS_CFGR_FELIM_Pos )  |
                                        ( reload     << CRS_CFGR_RELOAD_Pos ) );

            Crs_Set_RegVal( CRS_REG_CFGR, CRS_REG_CFGR_CONFIG_MASK, cfgValue );

            retState = Crs_Reg_Wait_RegVal( CRS_REG_CFGR, CRS_REG_CFGR_CONFIG_MASK, cfgValue );
        }
        else
        {
            /* Configuration register is write-protected while the counter runs */
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        /* Value is out of its register field, nothing is written */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Writes the trim value of the oscillator and verifies it by read-back.
 *
 * The trim is controlled by the hardware (read-only) while the automatic trimming runs
 * (CRS_CR.AUTOTRIMEN), the write is refused then.
 *
 * \param trimming [in]: Trim value, at most \ref CRS_TRIMMING_MAX
 *
 * \return Returns \ref CRS_REQUEST_OK if the value read back within the timeout.
 *         Returns \ref CRS_REQUEST_ERROR for a value out of the field, for the running automatic
 *         trimming (nothing is written) or when the read-back does not match.
 */
crs_RequestState_t Crs_Reg_Set_Trimming( crs_Trimming_t trimming )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    if( CRS_TRIMMING_MAX >= trimming )
    {
        const crs_FlagState_t autoTrimFlag = Crs_Get_FlagState( Crs_Get_RegBit( CRS_REG_CR, CRS_CR_AUTOTRIMEN ) );

        if( CRS_FLAG_INACTIVE == autoTrimFlag )
        {
            const uint32_t trimValue = ( trimming << CRS_CR_TRIM_Pos );

            Crs_Set_RegVal( CRS_REG_CR, CRS_CR_TRIM, trimValue );

            retState = Crs_Reg_Wait_RegVal( CRS_REG_CR, CRS_CR_TRIM, trimValue );
        }
        else
        {
            /* Trim is read-only while the automatic trimming runs */
            retState = CRS_REQUEST_ERROR;
        }
    }
    else
    {
        /* Value is out of the field, nothing is written */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Reads the trim value of the oscillator.
 *
 * \return Current trim value (controlled by the hardware while the automatic trimming runs)
 */
crs_Trimming_t Crs_Reg_Get_Trimming( void )
{
    const uint32_t trimValue = Crs_Get_RegVal( CRS_REG_CR, CRS_CR_TRIM );

    return ( trimValue >> CRS_CR_TRIM_Pos );
}


/**
 * \brief Starts the trimming (frequency error counter and automatic trimming) and verifies it.
 *
 * The flags of the earlier synchronization events are cleared before the start.
 *
 * \return Returns \ref CRS_REQUEST_OK if both bits read back within the timeout,
 *         otherwise \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Reg_Set_TrimmingStart( void )
{
    Crs_Write_RegVal( CRS_REG_ICR, CRS_REG_ICR_ALL_MASK );

    Crs_Set_RegVal( CRS_REG_CR, CRS_REG_CR_TRIMMING_MASK, CRS_REG_CR_TRIMMING_MASK );

    return ( Crs_Reg_Wait_RegVal( CRS_REG_CR, CRS_REG_CR_TRIMMING_MASK, CRS_REG_CR_TRIMMING_MASK ) );
}


/**
 * \brief Stops the trimming (frequency error counter and automatic trimming) and verifies it.
 *
 * The oscillator keeps the last trim value, the flags of the synchronization events are cleared
 * after the stop.
 *
 * \return Returns \ref CRS_REQUEST_OK if both bits read back cleared within the timeout,
 *         otherwise \ref CRS_REQUEST_ERROR.
 */
crs_RequestState_t Crs_Reg_Set_TrimmingStop( void )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    Crs_Reset_RegBit( CRS_REG_CR, CRS_REG_CR_TRIMMING_MASK );

    retState = Crs_Reg_Wait_RegVal( CRS_REG_CR, CRS_REG_CR_TRIMMING_MASK, 0u );

    Crs_Write_RegVal( CRS_REG_ICR, CRS_REG_ICR_ALL_MASK );

    return ( retState );
}


/**
 * \brief Returns the state of the trimming.
 *
 * \return \ref CRS_FUNCTION_ACTIVE if the frequency error counter or the automatic trimming is
 *         enabled, otherwise \ref CRS_FUNCTION_INACTIVE.
 */
crs_FunctionState_t Crs_Reg_Get_TrimmingState( void )
{
    crs_FunctionState_t   retState     = CRS_FUNCTION_INACTIVE;
    const crs_FlagState_t trimmingFlag = Crs_Get_FlagState( Crs_Get_RegBit( CRS_REG_CR, CRS_REG_CR_TRIMMING_MASK ) );

    if( CRS_FLAG_ACTIVE == trimmingFlag )
    {
        retState = CRS_FUNCTION_ACTIVE;
    }
    else
    {
        retState = CRS_FUNCTION_INACTIVE;
    }

    return ( retState );
}


/**
 * \brief Enables the listed interrupt sources, disables the others and verifies it by read-back.
 *
 * \param irqMask [in]: Interrupt sources to enable (bit mask of \ref crs_Irq_t)
 *
 * \return Returns \ref CRS_REQUEST_OK if the enable bits read back within the timeout.
 *         Returns \ref CRS_REQUEST_ERROR for an unknown interrupt source (nothing is written)
 *         or when the read-back does not match.
 */
crs_RequestState_t Crs_Reg_Set_IrqMask( crs_IrqMask_t irqMask )
{
    crs_RequestState_t    retState    = CRS_REQUEST_ERROR;
    const crs_FlagState_t unknownFlag = Crs_Get_FlagState( irqMask & ~( (crs_IrqMask_t)CRS_IRQ_ALL ) );

    if( CRS_FLAG_INACTIVE == unknownFlag )
    {
        uint32_t enableValue = 0u;

        for( uint32_t itemIdx = 0u; CRS_REG_IRQ_ENABLE_CNT > itemIdx; itemIdx++ )
        {
            const crs_IrqMask_t   irqItem = (crs_IrqMask_t)crs_IrqEnableLut[ itemIdx ].IrqSource;
            const crs_FlagState_t irqFlag = Crs_Get_FlagState( irqMask & irqItem );

            if( CRS_FLAG_ACTIVE == irqFlag )
            {
                enableValue |= crs_IrqEnableLut[ itemIdx ].EnableMask;
            }
            else
            {
                /* Interrupt source is not enabled */
            }
        }

        Crs_Set_RegVal( CRS_REG_CR, CRS_REG_CR_IRQ_MASK, enableValue );

        retState = Crs_Reg_Wait_RegVal( CRS_REG_CR, CRS_REG_CR_IRQ_MASK, enableValue );
    }
    else
    {
        /* Unknown interrupt source, nothing is written */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Generates one synchronization event by software.
 *
 * The event is processed by the frequency error counter only, the request is therefore refused
 * while the counter is disabled. The bit is cleared by the hardware, it is not verified.
 *
 * \return Returns \ref CRS_REQUEST_OK if the event was requested, \ref CRS_REQUEST_ERROR if
 *         the frequency error counter is disabled.
 */
crs_RequestState_t Crs_Reg_Generate_Sync( void )
{
    crs_RequestState_t    retState    = CRS_REQUEST_ERROR;
    const crs_FlagState_t counterFlag = Crs_Get_FlagState( Crs_Get_RegBit( CRS_REG_CR, CRS_CR_CEN ) );

    if( CRS_FLAG_ACTIVE == counterFlag )
    {
        Crs_Set_RegBit( CRS_REG_CR, CRS_CR_SWSYNC );

        retState = CRS_REQUEST_OK;
    }
    else
    {
        /* Frequency error counter is disabled, the event would be lost */
        retState = CRS_REQUEST_ERROR;
    }

    return ( retState );
}


/**
 * \brief Returns the events (flags of the status register).
 *
 * \return Bit mask of \ref crs_Event_t items set by the hardware since they were cleared
 */
crs_EventMask_t Crs_Reg_Get_Events( void )
{
    crs_EventMask_t events    = CRS_EVENT_NONE;
    const uint32_t  isrFlags  = Crs_Get_RegVal( CRS_REG_ISR, CRS_REG_ISR_EVENT_MASK );

    for( uint32_t itemIdx = 0u; CRS_REG_EVENT_FLAG_CNT > itemIdx; itemIdx++ )
    {
        const crs_FlagState_t eventFlag = Crs_Get_FlagState( isrFlags & crs_EventFlagLut[ itemIdx ].FlagMask );

        if( CRS_FLAG_ACTIVE == eventFlag )
        {
            events |= (crs_EventMask_t)crs_EventFlagLut[ itemIdx ].Event;
        }
        else
        {
            /* Event is not signaled */
        }
    }

    return ( events );
}


/**
 * \brief Clears the flags of the listed events (write of the clear register).
 *
 * \note  One clear bit clears all error flags (TRIMOVF, SYNCMISS, SYNCERR), an error event
 *        listed in the mask clears the other error events as well.
 *
 * \param events [in]: Events to clear (bit mask of \ref crs_Event_t)
 */
void Crs_Reg_Clear_Events( crs_EventMask_t events )
{
    uint32_t        clearValue = 0u;
    crs_FlagState_t clearFlag  = CRS_FLAG_INACTIVE;

    for( uint32_t itemIdx = 0u; CRS_REG_EVENT_CLEAR_CNT > itemIdx; itemIdx++ )
    {
        const crs_FlagState_t eventFlag = Crs_Get_FlagState( events & crs_EventClearLut[ itemIdx ].EventMask );

        if( CRS_FLAG_ACTIVE == eventFlag )
        {
            clearValue |= crs_EventClearLut[ itemIdx ].ClearMask;
        }
        else
        {
            /* Event is not cleared */
        }
    }

    clearFlag = Crs_Get_FlagState( clearValue );

    if( CRS_FLAG_ACTIVE == clearFlag )
    {
        Crs_Write_RegVal( CRS_REG_ICR, clearValue );
    }
    else
    {
        /* Nothing to clear */
    }
}


/**
 * \brief Returns the frequency error captured at the last synchronization event.
 *
 * \return Error in ticks (CRS_ISR.FECAP) and the direction (CRS_ISR.FEDIR)
 */
crs_FreqError_t Crs_Reg_Get_FreqError( void )
{
    crs_FreqError_t       freqError;
    const uint32_t        isrValue      = Crs_Get_RegVal( CRS_REG_ISR, ( CRS_ISR_FECAP | CRS_ISR_FEDIR ) );
    const crs_FlagState_t directionFlag = Crs_Get_FlagState( isrValue & CRS_ISR_FEDIR );

    freqError.Ticks = ( ( isrValue & CRS_ISR_FECAP ) >> CRS_ISR_FECAP_Pos );

    if( CRS_FLAG_ACTIVE == directionFlag )
    {
        freqError.Direction = CRS_ERROR_DIR_DOWN;
    }
    else
    {
        freqError.Direction = CRS_ERROR_DIR_UP;
    }

    return ( freqError );
}

/* =========================== LOCAL FUNCTIONS ============================== */

/**
 * \brief Waits until the register (bit field) reads back the required value.
 *
 * \param regId    [in]: CRS register ID
 * \param regMask  [in]: Mask of the checked bits
 * \param regValue [in]: Required value of the masked bits
 *
 * \return Returns \ref CRS_REQUEST_OK if the value was read back within the
 *         timeout. Otherwise returns \ref CRS_REQUEST_ERROR.
 */
static crs_RequestState_t Crs_Reg_Wait_RegVal( crs_RegId_t regId, uint32_t regMask, uint32_t regValue )
{
    crs_RequestState_t retState = CRS_REQUEST_ERROR;

    for( uint32_t iterationCnt = 0u; CRS_REG_READBACK_TIMEOUT_RAW > iterationCnt; iterationCnt ++ )
    {
        const uint32_t readValue = Crs_Get_RegVal( regId, regMask );

        if( ( regValue & regMask ) == readValue )
        {
            retState = CRS_REQUEST_OK;
            break;
        }
        else
        {
            /* Register has not been updated yet */
            retState = CRS_REQUEST_ERROR;
        }
    }

    return ( retState );
}

/* =========================== INTERRUPT HANDLERS =========================== */

/* ================================ TASKS =================================== */
