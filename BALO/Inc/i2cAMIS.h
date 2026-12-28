/**
 *      i2cAMIS.h
 * 
 *      @file i2cAMIS.h provides the methods to control a stepper via TMC222 or AMIS-30624
 *      @author: Stefan Heinrich, Dennis Lotz
 *      Created on: Dez. 05, 2023
 */

#ifndef I2CAMIS_H_
#define I2CAMIS_H_

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// ******************** Predeclare Stepper Type ********************
typedef struct Stepper Stepper_t;

// ******************** TypeDefs ********************
typedef struct {
  uint8_t value;
  char *name;
  char *description;
  uint8_t (*get)(Stepper_t*);
  void (*set)(Stepper_t*, uint8_t);
} uint8Parameter_t;

typedef struct {
  uint16_t value;
  char *name;
  char *description;
  uint16_t (*get)(Stepper_t*);
  void (*set)(Stepper_t*, uint16_t);
} uint16Parameter_t;

typedef struct {
  int16_t value;
  char *name;
  char *description;
  int16_t (*get)(Stepper_t*);
  void (*set)(Stepper_t*, int16_t);
} int16Parameter_t;


typedef struct {
  uint32_t value;
  char *name;
  char *description;
  uint32_t (*get)(Stepper_t*);
  void (*set)(Stepper_t*, uint32_t);
} uint32Parameter_t;

typedef struct {
  I2C_TypeDef *i2c;
  char *name;
  char *description;
  I2C_TypeDef* (*get)(Stepper_t*);
  void (*set)(Stepper_t*, I2C_TypeDef*);
} i2cParameter_t;

enum {
    STEPPER_IC_UNKNOWN = 0,
    STEPPER_IC_TMC222 = 1,
    STEPPER_IC_AMIS30624 = 2
};

struct Stepper {	
  i2cParameter_t i2cBus;
  uint8Parameter_t i2cAddress;
  // V3.34: Aufrufe von 0x86 und fehlende I2C-Bestaetigungen je IC.
  uint32_t resetCalls, resetFailures;
  uint8Parameter_t icType;  // Aus den Statusantworten ermittelt, nur lesbar
  uint8Parameter_t iRun;
  uint8Parameter_t iHold;    // Aktueller Registerwert
  uint8_t iHoldOn;           // Sollwert aus StepperInit, bleibt beim Abschalten erhalten
  uint8Parameter_t vMin;
  uint8Parameter_t vMax;
  uint8Parameter_t stepMode;
  uint8Parameter_t rotationDirection;
  uint8Parameter_t acceleration; // ToDo: add name and description and setup
  uint8Parameter_t accelerationShape; // ToDo: add name and description and setup
  int16Parameter_t position; // ToDo: add name and description and setup
  uint16Parameter_t securePosition; // ToDo: add name and description and setup
  uint8Parameter_t pwmFrequency; // ToDo: add name and description and setup
  uint8Parameter_t pwmJitter; // ToDo: add name and description and setup
  uint8Parameter_t relativeMotionThreshold; // ToDo: add name and description and setup

  Stepper_t* (*get)(Stepper_t*);
  void (*set)(Stepper_t*, Stepper_t*);
 };


bool StepperInit(Stepper_t* stepper, I2C_TypeDef* i2cBus, uint8_t i2cAddress, uint8_t iRun, uint8_t iHold, uint8_t vMin, uint8_t vMax, uint8_t stepMode, uint8_t rotationDirection, uint8_t acceleration, uint16_t securePosition);
// Separate Vmax-Indizes nach IC-Erkennung, vor dem ersten SetMotorParam.
bool StepperInitByIC(Stepper_t* stepper, I2C_TypeDef* i2cBus, uint8_t i2cAddress, uint8_t iRun, uint8_t iHold, uint8_t vMin, uint8_t vMaxAmis, uint8_t vMaxTmc, uint8_t stepMode, uint8_t rotationDirection, uint8_t acceleration, uint16_t securePosition);
// TMC222: NULL bei fehlerfreiem Status, sonst Diagnose fuer die Anzeige.
const char *StepperTmcFault(Stepper_t *motor);
bool StepperSetPos(Stepper_t* stepper, int16_t value);
int16_t StepperGetPos(Stepper_t* stepper);
bool StepperReadPos(Stepper_t *stepper, int16_t *actual);
void StepperSoftStop(Stepper_t*);
void StepperHardStop(Stepper_t*);
bool StepperResetPosition(Stepper_t* stepper);
void StepperResetToDefault(Stepper_t*);
void StepperGoToSecurePosition(Stepper_t*);
bool StepperSetDualPosition(Stepper_t*, uint16_t, uint16_t);
int16_t StepperGetTargetPosition(Stepper_t*);
uint16_t StepperMaxGetRPM(Stepper_t*);

// ******************** Stepper ********************
extern const Stepper_t stepper;


#ifdef __cplusplus
}
#endif



#endif /* I2CAMIS_H_ */
