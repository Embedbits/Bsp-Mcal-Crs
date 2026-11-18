/**
 * \author Mr.Nobody
 * \file Crs_Reg.h
 * \ingroup Crs
 * \brief Crs module Reg component header file.
 *
 * This component contains functionality for register operations. It is private
 * to the module (the register access is not shared with other modules).
 *
 */

#ifndef CRS_CRS_REG_H
#define CRS_CRS_REG_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Crs_Types.h"                      /* Module types definition        */
/* ============================= TYPEDEFS =================================== */

/** \brief List of CRS registers */
typedef enum
{
    CRS_REG_CR  = 0u, /**< CRS control register                  */
    CRS_REG_CFGR    , /**< CRS configuration register            */
    CRS_REG_ISR     , /**< CRS interrupt and status register     */
    CRS_REG_ICR     , /**< CRS interrupt flag clear register     */
    CRS_REG_CNT       /**< Count of available CRS registers      */
}   crs_RegId_t;


/** \brief Interrupt sources (bit mask), the interrupt enable bits of the control register */
typedef enum
{
    CRS_IRQ_NONE          = 0x00u, /**< No interrupt source                                  */
    CRS_IRQ_SYNC_OK       = 0x01u, /**< Synchronization OK interrupt                         */
    CRS_IRQ_SYNC_WARNING  = 0x02u, /**< Synchronization warning interrupt                    */
    CRS_IRQ_ERROR         = 0x04u, /**< Synchronization or trimming error interrupt          */
    CRS_IRQ_EXPECTED_SYNC = 0x08u, /**< Expected synchronization interrupt                   */
    CRS_IRQ_ALL           = 0x0Fu  /**< All interrupt sources                                */
}   crs_Irq_t;


/** \brief Type used to store a bit mask of \ref crs_Irq_t items */
typedef uint32_t crs_IrqMask_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/** Highest value of the reload field (16-bit frequency error counter) */
#define CRS_REG_RELOAD_MAX                  ( 0xFFFFu )

/** Highest value of the frequency error limit field (8 bit) */
#define CRS_REG_ERROR_LIMIT_MAX             ( 0xFFu )

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

/* ---------------------------- Generic accessors --------------------------- */

void                        Crs_Set_RegBit              ( crs_RegId_t regId, uint32_t bitMask );
void                        Crs_Reset_RegBit            ( crs_RegId_t regId, uint32_t bitMask );
uint32_t                    Crs_Get_RegBit              ( crs_RegId_t regId, uint32_t bitMask );

void                        Crs_Set_RegVal              ( crs_RegId_t regId, uint32_t regMask, uint32_t regValue );
uint32_t                    Crs_Get_RegVal              ( crs_RegId_t regId, uint32_t regMask );
void                        Crs_Write_RegVal            ( crs_RegId_t regId, uint32_t regValue );

crs_FlagState_t             Crs_Get_FlagState           ( uint32_t flagBits );

/* ----------------------------- Register protocol -------------------------- */

crs_RequestState_t          Crs_Reg_Set_Config          ( crs_SyncSource_t syncSource,
                                                          crs_SyncPrescaler_t syncPrescaler,
                                                          crs_SyncPolarity_t syncPolarity,
                                                          uint32_t errorLimit,
                                                          uint32_t reload );

crs_RequestState_t          Crs_Reg_Set_Trimming        ( crs_Trimming_t trimming );
crs_Trimming_t              Crs_Reg_Get_Trimming        ( void );

crs_RequestState_t          Crs_Reg_Set_TrimmingStart   ( void );
crs_RequestState_t          Crs_Reg_Set_TrimmingStop    ( void );
crs_FunctionState_t         Crs_Reg_Get_TrimmingState   ( void );

crs_RequestState_t          Crs_Reg_Set_IrqMask         ( crs_IrqMask_t irqMask );

crs_RequestState_t          Crs_Reg_Generate_Sync       ( void );

crs_EventMask_t             Crs_Reg_Get_Events          ( void );
void                        Crs_Reg_Clear_Events        ( crs_EventMask_t events );

crs_FreqError_t             Crs_Reg_Get_FreqError       ( void );

#ifdef __cplusplus
}
#endif

#endif /* CRS_CRS_REG_H */
