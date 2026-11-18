/**
 * \author Mr.Nobody
 * \file Crs_Types.h
 * \ingroup Crs
 * \brief Crs module global types definition
 *
 * This file contains the types definitions used across the module and are
 * available for other modules through Port file.
 *
 */

/**
 * \defgroup Crs Crs
 * \brief Crs module
 */

#ifndef CRS_CRS_TYPES_H
#define CRS_CRS_TYPES_H
/* ============================== INCLUDES ================================== */
#include "stdint.h"                         /* Module types definition        */
#include "Gpio_Types.h"                     /* GPIO types definitions         */
#include "Stm32.h"                          /* Device features (USB_OTG_HS)   */
/* ========================== SYMBOLIC CONSTANTS ============================ */

/** Null pointer definition */
#define CRS_NULL_PTR                        ( ( void* ) 0u )

/** Lowest value of the HSI48 smooth trimming (6 bit TRIM field) */
#define CRS_TRIMMING_MIN                    ( 0u )

/** Highest value of the HSI48 smooth trimming (6 bit TRIM field) */
#define CRS_TRIMMING_MAX                    ( 63u )

/** Value of the HSI48 smooth trimming after the reset (middle of the trimming range) */
#define CRS_TRIMMING_DEFAULT                ( 32u )

/** Width of one field (port, pin, alternate function) of the encoded pin item */
#define CRS_PIN_FIELD_MASK                  ( 0x1Fu )

/** Port identification bit offset in encoded pin item */
#define CRS_PIN_PORT_BIT_OFFSET             ( 10u )

/** Pin identification bit offset in encoded pin item */
#define CRS_PIN_PIN_BIT_OFFSET              ( 5u )

/** Alternative function identification bit offset in encoded pin item */
#define CRS_PIN_AF_BIT_OFFSET               ( 0u )

/* ========================== EXPORTED MACROS =============================== */

/** Encodes the pin configuration (port, pin, alternate function) into one pin item */
#define CRS_PIN_BIT_MASK_ENCODE( PORT_ID, PIN_ID, AF_ID )   ( ( ( PORT_ID ) << CRS_PIN_PORT_BIT_OFFSET ) | \
                                                              ( ( PIN_ID  ) << CRS_PIN_PIN_BIT_OFFSET  ) | \
                                                              ( ( AF_ID   ) << CRS_PIN_AF_BIT_OFFSET   )   )

/** Extracts the port identification from the encoded pin item */
#define CRS_PIN_DECODE_PORT( CODED_VAL )    ( ( ( CODED_VAL ) >> CRS_PIN_PORT_BIT_OFFSET ) & CRS_PIN_FIELD_MASK )

/** Extracts the pin identification from the encoded pin item */
#define CRS_PIN_DECODE_PIN( CODED_VAL )     ( ( ( CODED_VAL ) >> CRS_PIN_PIN_BIT_OFFSET ) & CRS_PIN_FIELD_MASK )

/** Extracts the alternative function identification from the encoded pin item */
#define CRS_PIN_DECODE_AF( CODED_VAL )      ( ( ( CODED_VAL ) >> CRS_PIN_AF_BIT_OFFSET ) & CRS_PIN_FIELD_MASK )

/* ============================== TYPEDEFS ================================== */

/** \brief Type signaling major version of SW module */
typedef uint8_t crs_MajorVersion_t;


/** \brief Type signaling minor version of SW module */
typedef uint8_t crs_MinorVersion_t;


/** \brief Type signaling patch version of SW module */
typedef uint8_t crs_PatchVersion_t;


/** \brief Type signaling actual version of SW module */
typedef struct
{
    crs_MajorVersion_t Major; /**< Major version */
    crs_MinorVersion_t Minor; /**< Minor version */
    crs_PatchVersion_t Patch; /**< Patch version */
}   crs_ModuleVersion_t;


/** Function status enumeration */
typedef enum
{
    CRS_FUNCTION_INACTIVE = 0u, /**< Function status is inactive */
    CRS_FUNCTION_ACTIVE         /**< Function status is active   */
}   crs_FunctionState_t;


/** Enumeration used to signal request processing state */
typedef enum
{
    CRS_REQUEST_ERROR = 0u, /**< Processing request failed  */
    CRS_REQUEST_OK          /**< Processing request succeed */
}   crs_RequestState_t;


/** Flag states enumeration */
typedef enum
{
    CRS_FLAG_INACTIVE = 0u, /**< Inactive flag state */
    CRS_FLAG_ACTIVE         /**< Active flag state   */
}   crs_FlagState_t;


/** \brief Type used to store frequencies in Hz */
typedef uint32_t crs_FreqHz_t;


/** \brief Type used to store the trim value of the oscillator (width of the family) */
typedef uint32_t crs_Trimming_t;


/** \brief Type used to store the frequency error in ticks of the trimmed oscillator */
typedef uint32_t crs_ErrorTicks_t;


/** \brief Interrupt priority type definition */
typedef uint32_t crs_IrqPrio_t;


/**
 * \brief Synchronization sources of the device line (hardware restricted list).
 *
 * \note The USB start of frame \ref CRS_SYNC_SRC_USB_SOF is the one of the USB of the line selected
 *       by SYNCSRC = 10 (reset value): USB1 OTG HS on the STM32H7 lines, OTG_FS on STM32H7R / STM32H7S.
 *       SYNCSRC = 11 selects the second USB: USB2 OTG FS on the STM32H742 / H743 / H745 / H747 / H750 /
 *       H753 / H755 / H757 lines (\ref CRS_SYNC_SRC_USB2_SOF), OTG_HS on STM32H7R / STM32H7S
 *       (\ref CRS_SYNC_SRC_USB_HS_SOF); it is reserved on the other lines (RM0433, RM0399, RM0455,
 *       RM0468, RM0477 - CRS interconnection).
 */
typedef enum
{
    CRS_SYNC_SRC_USB_SOF = 0u, /**< Start of frame of the USB of the line (1 kHz), SYNCSRC = 10              */
    CRS_SYNC_SRC_LSE,          /**< LSE oscillator (32.768 kHz), SYNCSRC = 01                              */
    CRS_SYNC_SRC_PIN,          /**< External signal on the CRS_SYNC pin (see \ref crs_SyncPin_t), SYNCSRC = 00 */
#if defined(STM32H7RS)
    CRS_SYNC_SRC_USB_HS_SOF,   /**< Start of frame of OTG_HS (1 kHz), SYNCSRC = 11 (STM32H7R / STM32H7S)   */
#elif defined(USB2_OTG_FS)
    CRS_SYNC_SRC_USB2_SOF,     /**< Start of frame of USB2 OTG FS (1 kHz), SYNCSRC = 11 (STM32H74x / H75x) */
#endif /* STM32H7RS */
    CRS_SYNC_SRC_CNT           /**< Count of synchronization sources of the device           */
}   crs_SyncSource_t;


/** \brief Division of the synchronization signal before the frequency error counter */
typedef enum
{
    CRS_SYNC_PRESCALER_DIV_1 = 0u, /**< Synchronization signal not divided        */
    CRS_SYNC_PRESCALER_DIV_2,      /**< Synchronization signal divided by 2       */
    CRS_SYNC_PRESCALER_DIV_4,      /**< Synchronization signal divided by 4       */
    CRS_SYNC_PRESCALER_DIV_8,      /**< Synchronization signal divided by 8       */
    CRS_SYNC_PRESCALER_DIV_16,     /**< Synchronization signal divided by 16      */
    CRS_SYNC_PRESCALER_DIV_32,     /**< Synchronization signal divided by 32      */
    CRS_SYNC_PRESCALER_DIV_64,     /**< Synchronization signal divided by 64      */
    CRS_SYNC_PRESCALER_DIV_128,    /**< Synchronization signal divided by 128     */
    CRS_SYNC_PRESCALER_CNT         /**< Count of synchronization signal dividers  */
}   crs_SyncPrescaler_t;


/** \brief Active edge of the synchronization signal */
typedef enum
{
    CRS_SYNC_POLARITY_RISING = 0u, /**< Synchronization on the rising edge          */
    CRS_SYNC_POLARITY_FALLING,     /**< Synchronization on the falling edge         */
    CRS_SYNC_POLARITY_CNT          /**< Count of synchronization signal polarities  */
}   crs_SyncPolarity_t;


/**
 * \brief Pins of the CRS_SYNC signal (hardware restricted list, item encodes port, pin and
 *        alternate function).
 *
 * The CRS_SYNC pin is PB3 (alternate function 10) on all lines of the family. The pin is
 * the JTDO / TRACESWO pin after the reset, the configuration of the pin disables this
 * debug function.
 */
typedef enum
{
    /** CRS_SYNC pin connected to PB3 */
    CRS_SYNC_PIN_PB3    = CRS_PIN_BIT_MASK_ENCODE( GPIO_PORT_B  , GPIO_PIN_ID_3   , GPIO_ALT_FUNC_10  ),

    /** Identification of unused pin */
    CRS_SYNC_PIN_UNUSED = CRS_PIN_BIT_MASK_ENCODE( GPIO_PORT_CNT, GPIO_PIN_ID_CNT , GPIO_ALT_FUNC_CNT ),
}   crs_SyncPin_t;


/** \brief Synchronization state of the trimmed oscillator */
typedef enum
{
    CRS_SYNC_OFF = 0u,   /**< Trimming is stopped                                                                   */
    CRS_SYNC_TRIMMING,   /**< No synchronization event yet, or the error is not inside the tolerance (trim moves)   */
    CRS_SYNC_OK,         /**< The frequency error is inside the tolerance limit, the trim is optimal                */
    CRS_SYNC_WARNING,    /**< The error is above the warning limit (three times the tolerance), the trim moves fast */
    CRS_SYNC_ERROR       /**< The trim is at its limit, or the reference is missing / out of range                  */
}   crs_SyncState_t;


/** \brief Direction of the frequency error */
typedef enum
{
    CRS_ERROR_DIR_UP = 0u, /**< The oscillator runs above the target frequency (the trim shall be decremented) */
    CRS_ERROR_DIR_DOWN     /**< The oscillator runs below the target frequency (the trim shall be incremented) */
}   crs_ErrorDirection_t;


/** \brief Frequency error captured at the last synchronization event */
typedef struct
{
    crs_ErrorTicks_t     Ticks;     /**< Magnitude of the error in ticks of the 48 MHz clock */
    crs_ErrorDirection_t Direction; /**< Direction of the error                              */
}   crs_FreqError_t;


/** \brief Synchronization and trimming errors (bit mask) */
typedef enum
{
    CRS_ERROR_NONE              = 0x00u, /**< No error                                                          */
    CRS_ERROR_TRIM_LIMIT        = 0x01u, /**< The automatic trimming reached the end of the trimming range      */
    CRS_ERROR_SYNC_MISSED       = 0x02u, /**< No synchronization event inside the range (reference missing, or
                                              oscillator too fast)                                            */
    CRS_ERROR_SYNC_OUT_OF_RANGE = 0x04u, /**< Synchronization event arrived too early (oscillator too slow)     */
    CRS_ERROR_ALL               = 0x07u  /**< All possible errors                                               */
}   crs_Error_t;


/**
 * \brief Events of the synchronization (bit mask), the flags of the status register.
 *
 * The events are sticky: the hardware sets the flag and it stays set until the event is
 * acknowledged (by the interrupt handler, by \ref Crs_Task for the events without enabled
 * interrupt, or by \ref Crs_Set_EventsClear). The three error events (trimming limit,
 * synchronization missed, synchronization out of range) share one acknowledge bit of the
 * hardware, so an acknowledged error event acknowledges all pending error events.
 */
typedef enum
{
    CRS_EVENT_NONE              = 0x00u, /**< No event                                                       */
    CRS_EVENT_SYNC_OK           = 0x01u, /**< Synchronization event with the error below the warning limit   */
    CRS_EVENT_SYNC_WARNING      = 0x02u, /**< Synchronization event with the error above the warning limit   */
    CRS_EVENT_EXPECTED_SYNC     = 0x04u, /**< Counter reached zero (synchronization expected)                */
    CRS_EVENT_TRIM_LIMIT        = 0x08u, /**< Trimming overflow or underflow                                 */
    CRS_EVENT_SYNC_MISSED       = 0x10u, /**< Synchronization event missed                                   */
    CRS_EVENT_SYNC_OUT_OF_RANGE = 0x20u, /**< Synchronization event arrived with the error out of the range  */
    CRS_EVENT_ERROR_ANY         = 0x38u, /**< Any of the error events (TRIM_LIMIT, SYNC_MISSED, OUT_OF_RANGE) */
    CRS_EVENT_ALL               = 0x3Fu  /**< All events                                                     */
}   crs_Event_t;


/** \brief Type used to store a bit mask of \ref crs_Event_t items */
typedef uint32_t crs_EventMask_t;


/** \brief Expected synchronization callback type (called from interrupt) */
typedef void ( crs_ExpectedSyncIsr_t )( void );


/** \brief Synchronization OK callback type (called from interrupt) */
typedef void ( crs_SyncOkIsr_t )( void );


/** \brief Synchronization warning callback type (called from interrupt) */
typedef void ( crs_SyncWarningIsr_t )( void );


/**
 * \brief Synchronization error callback type (called from interrupt).
 *
 * \param errorMask [in]: Errors reported by the hardware (\ref crs_Error_t bit mask)
 */
typedef void ( crs_ErrorIsr_t )( crs_Error_t errorMask );


/** \brief Type used to store CRS configuration */
typedef struct
{
    /** Synchronization source (the sources of the device line only) */
    crs_SyncSource_t        SyncSource;

    /** Frequency of the synchronization signal after the prescaler in Hz. The reload value of the
     *  counter is calculated from the target and this frequency, the combination has to fit the
     *  16-bit counter (48 MHz target: at least 733 Hz). */
    crs_FreqHz_t            SyncFrequency;

    /** Frequency of the trimmed oscillator in Hz (48 MHz, limited to the trimming coverage of the HSI48) */
    crs_FreqHz_t            TargetFrequency;

    /** Division of the synchronization signal (fast external reference) */
    crs_SyncPrescaler_t     SyncPrescaler;

    /** Active edge of the synchronization signal */
    crs_SyncPolarity_t      SyncPolarity;

    /** Trim written by the initialization (the value read by \ref Crs_Get_Trimming at the last run, or
     *  \ref CRS_TRIMMING_DEFAULT); the automatic trimming continues from this value */
    crs_Trimming_t          StartTrimming;

    /** Expected synchronization callback, \ref CRS_NULL_PTR - interrupt not used */
    crs_ExpectedSyncIsr_t  *ExpectedSyncIsr;

    /** Synchronization OK callback, \ref CRS_NULL_PTR - interrupt not used */
    crs_SyncOkIsr_t        *SyncOkIsr;

    /** Synchronization warning callback, \ref CRS_NULL_PTR - interrupt not used */
    crs_SyncWarningIsr_t   *SyncWarningIsr;

    /** Synchronization error callback, \ref CRS_NULL_PTR - interrupt not used */
    crs_ErrorIsr_t         *ErrorIsr;

    /** Interrupt priority (0 - highest priority), used when at least one callback is configured */
    crs_IrqPrio_t           IrqPriority;
}   crs_Config_t;

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */


#endif /* CRS_CRS_TYPES_H */
