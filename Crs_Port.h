/**
 * \author Mr.Nobody
 * \file Crs_Port.h
 * \ingroup Crs
 * \brief Crs module public functionality
 *
 * This file contains all available public functionality, any other files shall
 * not used outside of the module.
 *
 */

#ifndef CRS_CRS_PORT_H
#define CRS_CRS_PORT_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================== INCLUDES ================================== */
#include "Crs_Types.h"                      /* Module types definition        */
/* ============================== TYPEDEFS ================================== */

/* ========================== SYMBOLIC CONSTANTS ============================ */

/* ========================== EXPORTED MACROS =============================== */

/* ========================== EXPORTED VARIABLES ============================ */

/* ========================= EXPORTED FUNCTIONS ============================= */

crs_ModuleVersion_t         Crs_Get_ModuleVersion           ( void );

crs_RequestState_t          Crs_Init                        ( const crs_Config_t * const crsConfig );
crs_RequestState_t          Crs_Deinit                      ( void );
void                        Crs_Task                        ( void );

crs_RequestState_t          Crs_Get_DefaultConfig           ( crs_Config_t * const crsConfig );

/* ------------------------------- Trimming control ------------------------- */

crs_RequestState_t          Crs_Set_AutoTrimActive          ( void );
crs_RequestState_t          Crs_Set_AutoTrimInactive        ( void );

crs_RequestState_t          Crs_Set_Trimming                ( crs_Trimming_t trimming );
crs_RequestState_t          Crs_Get_Trimming                ( crs_Trimming_t * const trimming );

crs_RequestState_t          Crs_Set_SoftwareSync            ( void );

/* ----------------------------- Synchronization state ---------------------- */

crs_RequestState_t          Crs_Get_SyncState               ( crs_SyncState_t * const syncState );
crs_RequestState_t          Crs_Get_FrequencyError          ( crs_FreqError_t * const frequencyError );
crs_RequestState_t          Crs_Set_EventsClear             ( crs_EventMask_t eventMask );

/* -------------------------------- Interrupts ------------------------------ */

crs_RequestState_t          Crs_Set_IrqPriority             ( crs_IrqPrio_t irqPrio );
crs_RequestState_t          Crs_Get_IrqPriority             ( crs_IrqPrio_t * const irqPrio );

/* ----------------------------------- Pins --------------------------------- */

crs_RequestState_t          Crs_InitSyncGpio                ( crs_SyncPin_t syncPin );

#ifdef __cplusplus
}
#endif

#endif /* CRS_CRS_PORT_H */
