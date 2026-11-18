/**
 * \author Mr.Nobody
 * \file Crs.h
 * \ingroup Crs
 * \brief Crs module common functionality header file.
 *
 * This file contains the common functionality used internally by the module,
 * and shall provide interface between the module and the application.
 *
 */

#ifndef CRS_CRS_H
#define CRS_CRS_H

#ifdef __cplusplus
extern "C" {
#endif

/* ============================= INCLUDES =================================== */
#include "Crs_Types.h"             /* Module types definitions       */
/* ============================= TYPEDEFS =================================== */

/** \brief Type used to store number of ticks of the trimmed oscillator between two synchronization events */
typedef uint32_t crs_Ticks_t;


/** \brief Configuration converted to the values of the hardware */
typedef struct
{
    crs_Ticks_t Reload;     /**< Reload value of the frequency error counter (ticks between the events - 1) */
    crs_Ticks_t ErrorLimit; /**< Frequency error limit (tolerance) in ticks of the trimmed oscillator       */
}   crs_CalcConfig_t;

/* ========================= SYMBOLIC CONSTANTS ============================= */

/* ========================= EXPORTED MACROS ================================ */

/* ========================= EXPORTED VARIABLES ============================= */

/* ======================== EXPORTED FUNCTIONS ============================== */

#ifdef __cplusplus
}
#endif

#endif /* CRS_CRS_H */
