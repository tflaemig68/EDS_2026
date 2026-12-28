/**
 *      i2cAMIS.c
 * 
 *      @file i2cAMIS.c provides the methods to control a stepper via TMC222 or AMIS-30624
 *      @author: Stefan Heinrich, Dennis Lotz
 *      Created on: Dez. 05, 2023
 */


#include <stdint.h>
#include <stdbool.h>
#include <stm32f4xx.h>
#include <mcalGPIO.h>
#include <mcalI2C.h>
#include <i2cAMIS.h>
#include <stddef.h>


// define the parameter names
char i2cBusName[] = "i2c Bus";
char i2cAddressName[] = "i2c Address";
char iRunName[] = "iRun";
char iHoldName[] = "iHold";
char vMinName[] = "vMin";
char vMaxName[] = "vMax";
char stepModeName[] = "StepMode";
char rotationDirectionName[] = "Rotation Directioin";
char accelerationName[] = "Acceleration";
char accelerationShapeName[] = "Acceleration Shape";
char positionName[] = "Position";
char securePositionName[] = "Secure Position";
char pwmFrequencyName[] = "PWM Frequency";
char pwmJitterName[] = "PWM Jitter";
char relativeMotionThresholdName[] = "Relative Motion Threshold";

// define the parameter descriptions
char i2cBusDescription[] = "The i2c bus the stepper is connected to.";
char i2cAddressDescription[] = "The i2c Address of the stepper.";
char iRunDescription[] = "Current amplitude value to be fed to each coil of the stepper";
char iHoldDescription[] = "Hold current for each coil of the stepper";
char vMinDescription[] = "Minimum speed of the stepper";
char vMaxDescription[] = "Maximum speed of the stepper";
char stepModeDescription[] = "The stepping mode of the stepper";
char rotationDirectionDescription[] = "This bit defines the rotation direction of the stepper";
char accelerationDescription[] = "The acceleration and deceleration between Vmin and Vmax";
char accelerationShapeDescription[] = "This bit defines if the acceleration is normal or if the stepper runs at Vmin";
char positionDescription[] = "The current position of the stepper";
char securePositionDescription[] = "The secure position of the stepper";
char pwmFrequencyDescription[] = "The PWM frequency of the stepper";
char pwmJitterDescription[] = "Whether jitter is added to the PWM signal";
char relativeMotionThresholdDescription[] = "The relative motion threshold used for motion detection";

// declare methods of the parameter and stepper structure
// has to be declared after the structre definintion
// because it depends on them

/**
 * set the i2c bus of the stepper inside the struct
 * @param Stepper_t* stepper - the instance of the stepper
 * @param I2C_TypeDef i2c - the i2c bus the stepper is connected to
 */
void setI2CBus(Stepper_t* stepper, I2C_TypeDef* i2c)
{
	stepper->i2cBus.i2c = i2c;
}

/**
 * get the i2c bus of the stepper
 * @param Stepper_t* stepper - the instance of the stepper
 * @returns I2C_TypeDef - the i2c bus the stepper is connected to
 */
I2C_TypeDef* getI2CBus(Stepper_t* stepper)
{
	return stepper->i2cBus.i2c;
}

/**
 * set the i2c address of the stepper inside the struct
 * @param Stepper_t* stepper - the instance of the stepper
 * @param uint8_t addr - the i2c address of the stepper
 */
void setI2CAddress(Stepper_t* stepper, uint8_t addr)
{
	stepper->i2cAddress.value = addr;
}

/**
 * get the i2c address of the stepper
 * @param Stepper_t* stepper - the instance of the stepper
 * @returns uint8_t - the i2c address of the stepper
 */
uint8_t getI2CAddress(Stepper_t* stepper)
{
	return stepper->i2cAddress.value;
}

// Beide ICs verwenden getrennte I2C-Transaktionen fuer Kommando und Antwort.
// Das erste Antwortbyte enthaelt 0x80 | 7-Bit-Adresse (E1 links, E0 rechts).
static bool readMotorStatus(Stepper_t *motor, uint8_t cmd, uint8_t data[8])
{
    I2C_TypeDef *bus = motor->i2cBus.i2c;
    uint8_t addr = motor->i2cAddress.value;
    if (i2cBurstWrite(bus, addr, &cmd, 1) != I2C_OK ||
        i2cBurstRead(bus, addr, data, 8) != I2C_OK ||
        data[0] != (0x80U | addr))
    {
        // Auch die bisherigen Getter duerfen keine Teilantwort auswerten.
        for (unsigned i = 0; i < 8; ++i) data[i] = 0;
        return false;
    }
    return true;
}

static bool getFullStatus1(Stepper_t *motor, uint8_t data[8])
{
    return readMotorStatus(motor, 0x81, data);
}

static bool getFullStatus2(Stepper_t *motor, uint8_t data[8])
{
    return readMotorStatus(motor, 0xFC, data);
}

// Vor dem ersten SetMotorParam beide Statusrahmen lesen. Die ICs haben
// keine gemeinsame Typ-ID. Beim TMC222 sind die unten geprueften Bits
// fest auf 1, beim AMIS30624 enthalten sie z.B. Stall- und Schwellwerte.
// Stimmen alle Bits ueberein, bleibt der TMC222 eine Zuordnung nach Muster.
static bool detectStepperIC(Stepper_t *motor)
{
    uint8_t s1[8], s2[8];
    motor->icType.value = STEPPER_IC_UNKNOWN;
    if (!getFullStatus1(motor, s1) || s1[6] != 0xFF ||
        !getFullStatus2(motor, s2) || !(s2[6] & 0x10U))
        return false;  // Feste Bits beider ICs oder Adresse ungueltig.

    // Die unteren drei Bits von s2[6] gehoeren zur sicheren Position.
    bool tmc = (s1[5] & 0x02U) && s1[7] == 0xFF &&
               (s2[6] & 0xF8U) == 0xF8U && s2[7] == 0xFF;
    motor->icType.value = tmc ? STEPPER_IC_TMC222 : STEPPER_IC_AMIS30624;
    return true;
}

static uint8_t getICType(Stepper_t *motor)
{
    return motor->icType.value;
}

// Erfolg nur bei vollstaendig bestaetigtem SetMotorParam-Telegramm.
static bool setMotorParam(Stepper_t* stepper)
{
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	uint8_t befehl = (uint8_t) 0x89;
	uint8_t data[8];

	data[0] = befehl;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = (stepper->iRun.value << 4) | (stepper->iHold.value);		// uint8_t xxxx|yyyy x=iRun y=iHold
	data[4] = (stepper->vMax.value << 4) | (stepper->vMin.value);			// uint8_t xxxx|yyyy x=vMax y=vMin
	data[5] = (stepper->securePosition.value >> 8) << 5 | (stepper->rotationDirection.value << 4) | stepper->acceleration.value;		// uint8_t xxx|y|zzzz   x=securePosition(10:8) y=rotationDirection z=acceleration(3:0)
	data[6] = (uint8_t) stepper->securePosition.value;					// =securePosition(7:0)
	// SetMotorParam (0x89), Bit 6 waehlt die PWM-Frequenz.
	data[7] = 0b10100010 | ((stepper->pwmFrequency.value) << 6) | ((stepper->accelerationShape.value) << 4) | ((stepper->stepMode.value) << 2) | (stepper->pwmJitter.value);
								// uint8_t 1|w|1|x|yy|1|z  w=pwmFrequency x=accelerationShape y=stepMode z=pwmJitter

	return i2cBurstWrite(i2c, Addr, data, 8) == I2C_OK;
}
void setStallParam5(Stepper_t* stepper)
{
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	uint8_t befehl = (uint8_t) 0x96;
	uint8_t data[6];

	data[0] = befehl;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = (stepper->iRun.value << 4) | (stepper->iHold.value);		// uint8_t xxxx|yyyy x=iRun y=iHold
	data[4] = (stepper->vMax.value << 4) | (stepper->vMin.value);			// uint8_t xxxx|yyyy x=vMax y=vMin
	data[5] = ((stepper->securePosition.value >> 3)& 0b1110000) | ((stepper->rotationDirection.value & 0b1)<< 4) | (stepper->acceleration.value);		// uint8_t xxx|y|zzzz   XXXXXXX  z=acceleration(3:0)
	i2cBurstWrite(i2c, Addr, data, 6);
}
void setStallParam(Stepper_t* stepper)
{
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	uint8_t befehl = (uint8_t) 0x96;
	uint8_t data[4];

	data[0] = befehl;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = (stepper->iRun.value << 4) | (stepper->iHold.value);		// uint8_t xxxx|yyyy x=iRun y=iHold
	data[4] = (stepper->vMax.value << 4) | (stepper->vMin.value);			// uint8_t xxxx|yyyy x=vMax y=vMin
	data[5] = ((stepper->securePosition.value >> 3)& 0b1110000) | ((stepper->rotationDirection.value & 0b1)<< 4) | (stepper->acceleration.value);		// uint8_t xxx|y|zzzz   XXXXXXX  z=acceleration(3:0)
	data[6] = (uint8_t) stepper->securePosition.value;					// =securePosition(7:0)
	// this line for set Stall Param 0x96
	data[7] = 0b10100010 | (stepper->pwmFrequency.value << 6) | (stepper->accelerationShape.value << 4) | (stepper->stepMode.value << 2) | stepper->pwmJitter.value;	// uint8_t ooo|x|yy|d|z  o=FS2Stall x=accelerationShape y=stepMode d =DC100SfEn z=pwmJitter
	//data[7]=0b00001100;				// xxx|y|zz|xx  x=N/A y=AccShape z=stepMode
	i2cBurstWrite(i2c, Addr, data, 4);
}



void setIRun(Stepper_t* stepper, uint8_t value)
{
	stepper->iRun.value = value;
	setStallParam5(stepper);
}

/**
 * get the currently set operating current
 * @param Stepper_t* stepper - the instance of the stepper
 * @returns uint8_t - the currently set operating current
 */
uint8_t getIRun(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->iRun.value = data[1] >> 4; // iRun is in the second register
	ui_ret = stepper->iRun.value;
	return ui_ret;
}

/**
 * set the holding current
 * @param Stepper_t* stepper - the stepper to set the holding current
 * @param uint8_t value - the new holding current
 * @returns void
 */
void setIHold(Stepper_t* stepper, uint8_t value)
{
    // Nur bestaetigte Aenderungen speichern, damit StepperIHold nach
    // einem I2C-Fehler beim naechsten Aufruf erneut schreiben kann.
    uint8_t previous = stepper->iHold.value;
    stepper->iHold.value = value & 0x0FU;
    if (!setMotorParam(stepper)) stepper->iHold.value = previous;
}

/**
 * get the currently set holding current
 * @param Stepper_t* stepper - the stepper to read the current from
 * @returns uint8_t - the currently set holding current
 */
uint8_t getIHold(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->iHold.value = data[1] & (uint8_t) 0b00001111;
	ui_ret = stepper->iHold.value;
	return ui_ret;
}

/**
 * set the minimum speed
 * @param Stepper_t* stepper - the stepper to set the minimum speed
 * @param uint8_t value - the new minimum speed
 * @returns void
 */
void setVMin(Stepper_t* stepper, uint8_t value)
{
	stepper->vMin.value = value;
	setStallParam5(stepper);
}

/**
 * get the currently set minimum speed
 * @param Stepper_t* stepper - the stepper to read the current from
 * @returns uint8_t - the currently set minimum speed
 */
uint8_t getVMin(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->vMin.value = data[2] & (uint8_t) 0b00001111;
	ui_ret = stepper->vMin.value;
	return ui_ret;
}

/**
 * set the maximum speed
 * @param Stepper_t* stepper - the stepper to set the maximum speed
 * @param uint8_t value - the new maximum speed
 * @returns void
 */
void setVMax(Stepper_t* stepper, uint8_t value)
{
	stepper->vMax.value = value;
	setStallParam5(stepper);
}

/**
 * get the maximum speed
 * @param Stepper_t* stepper - the stepper to read the maximum speed from
 * @returns uint8_t - the currently set maximum speed
 */
uint8_t getVMax(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->vMax.value = data[2] >> 4;
	ui_ret = stepper->vMax.value;
	return ui_ret;
}

/**
 * set the new stepping mode
 *  `0x0`: 1/2  stepping
 *  `0x1`: 1/4  stepping
 *  `0x2`: 1/8  stepping
 *  `0x3`: 1/16 stepping
 *
 * @param Stepper_t* stepper - the stepper to set the stepping mode
 * @param uint8_t value `0x0` .. `0x3` - for more information view data sheet 
 * @returns void
 */
void setStepMode(Stepper_t* stepper, uint8_t value)
{
	stepper->stepMode.value = value;
	setStallParam(stepper);
}

/**
 * get the currently set stepping mode
 *  `0x0`: 1/2  stepping
 *  `0x1`: 1/4  stepping
 *  `0x2`: 1/8  stepping
 *  `0x3`: 1/16 stepping
 *
 * @param Stepper_t* stepper - the stepper to read the stepping mode from
 * @returns uint8_t - `0x0` .. `0x3`
 */
uint8_t getStepMode(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->stepMode.value = data[3] >> 5;
	ui_ret = stepper->stepMode.value;
	return ui_ret;
}

/**
 * set the set rotation direction cw / ccw
 * @param Stepper_t* stepper - the stepper to set the rotation direction
 * @param uint8_t value - 0x0 / 0x1, this translates to cw or ccw - for more information view data sheet
 * @returns void
 */
void setRotDir(Stepper_t* stepper, uint8_t value)
{
	stepper->rotationDirection.value = value;
	setStallParam5(stepper);
}

/**
 * get the currently set rotation direction cw / ccw
 * @param Stepper_t* stepper - the stepper to read the rotation direction from
 * @returns uint8_t - returns 0 or 1
 */
uint8_t getRotDir(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->rotationDirection.value = data[3] >> 4;
	stepper->rotationDirection.value = stepper->rotationDirection.value & 0b00000001;
	ui_ret = stepper->rotationDirection.value;
	return ui_ret;
}

/**
 * set the acceleration
 * @param Stepper_t* stepper - the stepper to set the acceleration
 * @param uint32_t value - the acceleration value
 * @returns void
 */
void setAccel(Stepper_t* stepper, uint8_t value)
{
	stepper->acceleration.value = value;
	setStallParam5(stepper);
}

/**
 * get the acceleration
 * @param Stepper_t* stepper - the stepper to read the acceleration from
 * @returns uint8_t - the acceleration value: 0x0 .. 0xF, 49Full−step/s^2 .. 40047Full−step/s^2 - for more information view data sheet
 */
uint8_t getAccel(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->acceleration.value = data[3] & (uint8_t) 0b00001111;
	ui_ret =stepper->acceleration.value;
	return ui_ret;
}

/**
 * set the secure position
 * @param Stepper_t* stepper - the stepper to set the secure position
 * @param uint8_t value - the shaft value
 * @returns void
 */
void setSecPos(Stepper_t* stepper, uint16_t value)
{
	stepper->securePosition.value = value;
	setStallParam(stepper);
}

/**
 * get the currently set secure position. This is the position to which the motor is driven
 * if a HW pin connection is lost. If `<SecPos[10:2]> = 0x400`, secure positioning is disabled;
 * the stepper−motor will be kept in the position occupied at the moment these events occur.
 * 
 * @param Stepper_t* stepper - the stepper to read the secure position from
 * @returns uint32_t - the secure position of the stepper 
 */
uint16_t getSecPos(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus2(stepper, data);
	stepper->securePosition.value = ((uint16_t)data[6] << 8) + (uint16_t)data[5];
	stepper->securePosition.value &= (uint16_t) 0x01FF;
	ui_ret = stepper->securePosition.value;
	return ui_ret;
}

/**
 * set the acceleration shape
 * 
 * @param Stepper_t* stepper - the stepper to set the acceleration shape
 * @param uint8_t value - 0x0 / 0x1, `0`: normal acceleration from vMin to vMax, `1`: motion at vMin without acceleration - for more information view data sheet 
 * @returns void
 */
void setAccelShape(Stepper_t *stepper, uint8_t value)
{
	stepper->accelerationShape.value = value;
	setStallParam(stepper);
}

/**
 * get the currently set acceleration shape
 * 
 * @param stepper -  the acceleration is read from the pointer stepper
 * @returns uint8_t
 * @retval 0 : normal acceleration from vMin to vMax, `
 * @retval 1 : motion at vMin without acceleration
 */
uint8_t getAccelShape(Stepper_t* stepper)
{
	uint8_t data[8], ui_ret;
	getFullStatus1(stepper, data);
	stepper->accelerationShape.value = data[3] >> 7;
	ui_ret = stepper->accelerationShape.value;
	return ui_ret;
}

/**
 * get the current position of the stepper
 *
 * @param 	stepper - the stepper to read the acceleration shape from
 * @returns uint16_t current Position `-30000` .. `+30000`
 * @brief	it takes at 100kHz of I2C Clock  1,16ms
 */
int16_t StepperGetPos(Stepper_t* stepper)
{
    int16_t actual;
    if (StepperReadPos(stepper, &actual)) return actual;
    return stepper->position.value;
}

// Fuer Regler, die eine frische Position benoetigen. Bei I2C-Fehler
// darf kein vorheriger SetPosition-Sollwert als Messung eingehen.
bool StepperReadPos(Stepper_t *stepper, int16_t *actual)
{
    uint8_t data[3];
    uint8_t cmd = 0xFC;
    I2C_TypeDef *bus = stepper->i2cBus.i2c;
    uint8_t addr = stepper->i2cAddress.value;
    // Bei Busfehlern keine unvollstaendige Position uebernehmen.
    if (i2cBurstWrite(bus, addr, &cmd, 1) == I2C_OK &&
        i2cBurstRead(bus, addr, data, 3) == I2C_OK && data[0] == (0x80U | addr))
    {
        *actual = (int16_t)(((uint16_t)data[1] << 8) | data[2]);
        stepper->position.value = *actual;
        return true;
    }
    return false;
}

/**
 * set the new target position of the stepper
 * 
 * 
 *  Stepping Mode     Position Range       Full Range Excursion   Number of Bits
 * 
 *  1/2  stepping:    −4096 to +4095          8192 half−steps           13
 *  1/4  stepping:    −8192 to +8191         16384 micro−steps          14
 *  1/8  stepping:   −16384 to +16383        32768 micro−steps          15
 *  1/16 stepping:   −32768 to +32767        65536 micro−steps          16
 *
 * @param Stepper_t* stepper - the stepper to set the position
 * @param int step - the step the stepper shall go to - for more information view data sheet 
 * @returns true wenn der I2C-Schreibzugriff erfolgreich war.
 */
bool StepperSetPos(Stepper_t* stepper, int16_t value)
{ // was setPosition
	// it takes at 100KHz I2C Clock 1,18ms
	stepper->position.value = value;
	uint8_t befehl = (uint8_t) 0x8B;
	uint8_t data[5];
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;

	data[0] = befehl; 		// first byte is the 'SetMotorParam' command
	data[1] = 0xFF; 		// second byte is 0xFF
	data[2] = 0xFF; 		// third byte is 0xFF
	data[3] = (uint8_t) (stepper->position.value >> 8); 						// forth byte is the first 8 bits of the data
	data[4] = (uint8_t) (stepper->position.value & 0b0000000011111111); 		// fifth byte is the last 8 bits of the data
	// V3.8: fehlgeschlagene Zielbefehle im Diagnoselauf erkennen.
    return i2cBurstWrite(i2c, Addr, data, 5) == I2C_OK;
}

/**
 * get the PWM frequency not available
*/
/**
 * set the PWM frequency
 * @param Stepper_t* stepper - the stepper to set the PWM frequency
 * @param uint8_t value - the new PWM frequency: default 0x0 = 22kHz; 0x1 = 44kHz no more annoying motor sound - for more information view data sheet
*/
void setPWMFrequency(Stepper_t* stepper, uint8_t value)
{
	stepper->pwmFrequency.value = value;
	setMotorParam(stepper);
	/*
	uint8_t befehl = (uint8_t) 0x89;
	uint8_t data[8];
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	
	data[0] = befehl; 		// first byte is the 'SetMotorParam' command
	data[1] = 0xFF; 		// second byte is 0xFF
	data[2] = 0xFF; 		// third byte is 0xFF
	data[3] = (stepper->iRun.value << 4) | stepper->iHold.value; 	// forth byte is iRun and iHold
	data[4] = (stepper->vMax.value << 4) | stepper->vMin.value; 	// fifth byte is vMax and vMin
	data[5] = (stepper->securePosition.value >> 3) | (stepper->rotationDirection.value << 4) | stepper->acceleration.value; 	// sixth byte is securePosition(10:8), rotationDirection and acceleration
	data[6] = (uint8_t)(stepper->securePosition.value); 	// seventh byte is securePosition(7:0)
	data[7] = 0x10100010 | (stepper->pwmFrequency.value << 6) | (value << 4) | (stepper->stepMode.value) | stepper->pwmJitter.value;	// pwmFrequency, AccShape, stepMode, pwmJitter
	i2cBurstWrite(i2c, Addr, data, 8); 	// send the data to the stepper
	*/
}

/**
 * get the PWM Jitter
 * @param 	stepper - the stepper to read the PWM Jitter from
 * @returns uint8_t - the currently set PWM Jitter
*/
uint8_t getPWMJitter(Stepper_t* stepper) {
	uint8_t data[8];
	getFullStatus2(stepper, data);
	stepper->pwmJitter.value = data[7] & (uint8_t) 0x0000001F;
	return stepper->pwmJitter.value;
}


/**
 * set the PWM Jitter
 * @param Stepper_t* stepper - the stepper to set the PWM Jitter
 * @param uint8_t value - the new PWM Jitter: 0x0 / 0x1 - for more information view data sheet
*/
void setPWMJitter(Stepper_t* stepper, uint8_t value)
{
	stepper->pwmJitter.value = value;
	setMotorParam(stepper);
/**

	uint8_t befehl = (uint8_t) 0x89;
	uint8_t data[8];
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	
	data[0] = befehl; 		// first byte is the 'SetMotorParam' command
	data[1] = 0xFF; 		// second byte is 0xFF
	data[2] = 0xFF; 		// third byte is 0xFF
	data[3] = (stepper->iRun.value << 4) | stepper->iHold.value; 	// forth byte is iRun and iHold
	data[4] = (stepper->vMax.value << 4) | stepper->vMin.value; 	// fifth byte is vMax and vMin
	data[5] = (stepper->securePosition.value >> 3) | (stepper->rotationDirection.value << 4) | stepper->acceleration.value; 	// sixth byte is securePosition(10:8), rotationDirection and acceleration
	data[6] = (uint8_t)(stepper->securePosition.value); 	// seventh byte is securePosition(7:0)
	data[7] = 0b10100010 | (stepper->pwmFrequency.value << 6) | (	stepper->accelerationShape.value << 4) | (stepper->stepMode.value << 2) | stepper->pwmJitter.value;	// 1|w|1|x|yy|1|z  w = pwmFrequency, x = accelerationShape, y = stepMode, z = pwmJitter
	i2cBurstWrite(i2c, Addr, data, 8); 	// send the data to the stepper
*/
}

/**
 * get the current relative motion threshold
 * 
 * @param Stepper_t* stepper - the stepper to read the relative motion threshold from
 * @returns uint8_t - the currently set relative motion threshold
 */
uint8_t getRelativeMotionThreshold(Stepper_t* stepper) {
	uint8_t data[8];
	getFullStatus1(stepper, data);
	stepper->relativeMotionThreshold.value = data[7] & (uint8_t) 0x00001111;
	return stepper->relativeMotionThreshold.value;
}

/**
 * set the new relative motion threshold
 * 
 * @param Stepper_t* stepper - the stepper to set the relative motion threshold
 * @param uint8_t value - the new relative motion threshold
 * @returns void
 */
void setRelativeMotionThreshold(Stepper_t* stepper, uint8_t value)
{
	stepper->relativeMotionThreshold.value = value;
	uint8_t befehl = (uint8_t) 0x96;
	uint8_t data[8];
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;

	data[0] = befehl; 		// first byte is the 'SetStallParam' command
	data[1] = 0xFF; 		// second byte is 0xFF
	data[2] = 0xFF; 		// third byte is 0xFF
	data[3] = (stepper->iRun.value << 4) | stepper->iHold.value; 	// forth byte is iRun and iHold
	data[4] = (stepper->vMax.value << 4) | stepper->vMin.value; 	// fifth byte is vMax and vMin
	data[5] = (stepper->rotationDirection.value << 4) | stepper->acceleration.value; 	// xxx|y|zzzz x = MinSamples (default = 000), y = rotationDirection, z = acceleration
	data[6] = 0b00001111 & stepper->relativeMotionThreshold.value; 	// xxxx|yyyy x = absolute motion threshold (use 0), y = relative motion threshold
	data[7] = (stepper->accelerationShape.value << 4) | (stepper->stepMode.value << 2) | stepper->pwmJitter.value;	// vvv|w|xx|y|z    v = FS2StallEn (use 0), w = accelerationShape, x = stepMode, y = DC100StEn (default = 0), z = pwmJitter
	i2cBurstWrite(i2c, Addr, data, 8); 	// send the data to the stepper
}


// 
//  ======================================================================================== stepper methods below  ========================================================================================
//




/**
 * get the current target position of the stepper
 *
 * @param 	stepper - the stepper to read the data from
 * @returns uint16_t 16bit integer `-30000` .. `+30000`
 */
int16_t StepperGetTargetPosition(Stepper_t* stepper) { // falls probleme auftreten zurück zu int als return type
	uint8_t data[8];
	getFullStatus2(stepper, data);
	return (int16_t)((((uint16_t) data[3]) << 8) | (uint16_t) data[4]);
}

/**
 * gets the maxiumum achievable speed of the stepper in rpm with the current configuration
 *
 * @param Stepper_t* stepper - the stepper instance
 * @returns int rpm
 */
uint16_t   StepperGetMaxRPM(Stepper_t* stepper) {
	uint16_t rpm;
	uint16_t data = (uint16_t) stepper->vMax.value;

	rpm = ((((uint16_t) 973) * data) / ((uint16_t) 15)) + ((uint16_t) 99);
	rpm = rpm * 3.3;
	return rpm;
}


/**
 * resets the position of the stepper to `0`.
 *
 * @param Stepper_t* stepper - the stepper instance
 * @returns true bei bestaetigtem I2C-Befehl
 */
bool StepperResetPosition(Stepper_t* stepper)
{
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	uint8_t befehl = (uint8_t) 0x86;
	// V3.34: Direkt am Busaufruf zaehlen, unabhaengig vom Betriebsmodus.
	++stepper->resetCalls;
	bool ok = i2cBurstWrite(i2c, Addr, &befehl, 1) == I2C_OK;
	if (!ok) ++stepper->resetFailures;
	return ok;
}


/**
 * sets the target position to the saved `Secure Position`
 *
 * @param Stepper_t* stepper - the stepper instance
 * @returns void
 */
void StepperGoToSecurePosition(Stepper_t* stepper)
{
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	uint8_t befehl = (uint8_t) 0x84;
	i2cBurstWrite(i2c, Addr, &befehl,1);
}


/**
 * resets the stepper configuration to the default values (datasheet & OTP memory)
 *
 * @param Stepper_t* stepper - the stepper instance
 * @returns void
 */
void StepperResetToDefault(Stepper_t* stepper)
{
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	uint8_t befehl = (uint8_t) 0x87;
	i2cBurstWrite(i2c, Addr, &befehl, 1);
}


/**
 * slows down the current movement to vMin before stopping it completely
 *
 * @param Stepper_t* stepper - the stepper instance
 * @returns void
 */
void StepperSoftStop (Stepper_t* stepper)
{
	uint8_t befehl = (uint8_t) 0x8F;
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	i2cBurstWrite(i2c, Addr, &befehl, 1);
}

/**
 * stops all movement immediately
 * after this command the `stepMotorInit(...)` has to be executed again to make the stepper function again
 *
 * @param Stepper_t* stepper - the stepper instance
 * @returns void
 */
void StepperHardStop (Stepper_t* stepper)
{
	uint8_t befehl = (uint8_t) 0x85;
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	i2cBurstWrite(i2c, Addr, &befehl, 1);
}


/**
 * This method is used for initialization, sets vMax and vMin, 
 * then lets the motor move first to pos1 then to pos2
 * and then sets the current position to 0.
 * 
 * 
 *  Stepping Mode     Position Range       Full Range Excursion   Number of Bits
 * 
 *  1/2  stepping:    −4096 to +4095          8192 half−steps           13
 *  1/4  stepping:    −8192 to +8191         16384 micro−steps          14
 *  1/8  stepping:   −16384 to +16383        32768 micro−steps          15
 *  1/16 stepping:   −32768 to +32767        65536 micro−steps          16
 *
 *
 * @param Stepper_t* stepper - the stepper to initialize
 * @param uint16_t pos1 - the first target step - for more information view data sheet
 * @param uint16_t pos2 - the second target step - for more information view data sheet
 * @returns true bei bestaetigtem I2C-Befehl
 */
bool StepperSetDualPosition(Stepper_t* stepper, uint16_t pos1, uint16_t pos2)
{
	uint8_t befehl = (uint8_t) 0x88;
	uint8_t data[8];
	I2C_TypeDef   *i2c;
	uint8_t Addr = stepper->i2cAddress.value;
	i2c = stepper->i2cBus.i2c;
	data[0] = befehl; 		// first byte is the 'setDualPosition' command
	data[1] = 0xFF; 		// second byte is 0xFF
	data[2] = 0xFF;			// third byte is 0xFF
	data[3] = (stepper->vMax.value << 4) | stepper->vMin.value; // forth byte is xxxx|yyyy x=vMax and y=vMin
	data[4] = (uint8_t) (pos1 >> 8); 						// fifth byte is the first 8 bits of pos1
	data[5] = (uint8_t) (pos1 & (uint16_t) 0b0000000011111111); 	// sixth byte is the last 8 bits of pos1
	data[6] = (uint8_t) (pos2 >> 8); 						// seventh byte is the first 8 bits of pos2
	data[7] = (uint8_t) (pos2 & (uint16_t) 0b0000000011111111); 	// eighth byte is the last 8 bits of pos2

	return i2cBurstWrite(i2c, Addr, data, 8) == I2C_OK;
}

// GetFullStatus1 (AMIS-30624, Tabelle 32) meldet die Schrittweite in
// Bit 6:5, anders als SetMotorParam (Bit 3:2). PWMFreq ist nicht lesbar.
static bool motorParamsMatch(const Stepper_t *motor, const uint8_t status[8])
{
    uint8_t currents = (motor->iRun.value << 4) | motor->iHold.value;
    uint8_t speeds = (motor->vMax.value << 4) | motor->vMin.value;
    uint8_t motion = (motor->accelerationShape.value << 7) |
                     (motor->stepMode.value << 5) |
                     (motor->rotationDirection.value << 4) | motor->acceleration.value;
    return status[1] == currents && status[2] == speeds && status[3] == motion &&
           status[6] == 0xFF;  // festes Byte zur Erkennung verschobener Antworten
}

// GetFullStatus1 quittiert u.a. StepLoss. Nur vor der Lernfahrt und
// nach dem Stop lesen, nie im 7-ms-Takt. Fehler vor dem Neustart melden.
const char *StepperTmcFault(Stepper_t *motor)
{
    if (motor->icType.value != STEPPER_IC_TMC222) return NULL;
    uint8_t s[8];
    if (!getFullStatus1(motor, s) || s[6] != 0xff) return "I2C";
    // TMC222 V1.12, 6.8.1: Status 2 und 3, Index ab Adressbyte.
    if (s[4] & 0x80) return "VddReset";
    if (s[4] & 0x10) return "UV2";
    if (s[4] & 0x0c) return "Temperatur";
    if (s[5] & 0x0c) return "Ueberstrom";
    if (s[5] & 0x01) return "CPFail";
    if (s[4] & 0x20) return "Spule";
    if (s[4] & 0x40) return "StepLoss";
    if (!motorParamsMatch(motor, s)) return "Parameter";
    return NULL;
}

// Erst nach erfolgreichem Ruecklesen darf der Motor die Startbewegung ausfuehren.
bool StepperInit(Stepper_t* stepper, I2C_TypeDef* i2cBus, uint8_t i2cAddress, uint8_t iRun, uint8_t iHold, uint8_t vMin, uint8_t vMax, uint8_t stepMode, uint8_t rotationDirection, uint8_t acceleration, uint16_t securePosition)
{
    // Bisherige Aufrufer verwenden fuer beide ICs denselben Vmax-Index.
    return StepperInitByIC(stepper, i2cBus, i2cAddress, iRun, iHold, vMin, vMax, vMax,
                           stepMode, rotationDirection, acceleration, securePosition);
}

bool StepperInitByIC(Stepper_t* stepper, I2C_TypeDef* i2cBus, uint8_t i2cAddress, uint8_t iRun, uint8_t iHold, uint8_t vMin, uint8_t vMaxAmis, uint8_t vMaxTmc, uint8_t stepMode, uint8_t rotationDirection, uint8_t acceleration, uint16_t securePosition)
{
	stepper->i2cBus.i2c = i2cBus;
    stepper->i2cAddress.value = i2cAddress;
    if (!detectStepperIC(stepper)) return false;

	stepper->iRun.value = iRun;
    stepper->iHoldOn = iHold & 0x0FU;
    stepper->iHold.value = stepper->iHoldOn;
	stepper->vMin.value = vMin;
	// V3.44: Vmax im Stillstand waehlen, damit auch die Ruecklesepruefung den IC-Sollwert nutzt.
    stepper->vMax.value = (stepper->icType.value == STEPPER_IC_TMC222) ? vMaxTmc : vMaxAmis;
	stepper->stepMode.value = stepMode;
	stepper->rotationDirection.value = rotationDirection;
	stepper->acceleration.value = acceleration;
	stepper->securePosition.value = securePosition;
    // AMIS30624: PWMFreq (Bit 6 im letzten SetMotorParam-Byte) = 1 fuer 44 kHz.
    // Beim TMC222 bleibt das Bit 0, da seine PWM-Frequenz fest ist.
    // Direkt im ersten Parametersatz senden, vor der Startbewegung.
    stepper->pwmFrequency.value =
        (stepper->icType.value == STEPPER_IC_AMIS30624) ? 1U : 0U;
    stepper->accelerationShape.value = 0;
    stepper->pwmJitter.value = 0;

    uint8_t status[8];
    if (!setMotorParam(stepper) || !getFullStatus1(stepper, status) ||
        !motorParamsMatch(stepper, status))
        return false;

    // Position nullen und die bisherige Startsequenz 2 -> 1 beibehalten.
    return StepperResetPosition(stepper) && StepperSetDualPosition(stepper, 2, 1);
}

/**
 * set the motor parameters to the values of the stepper
 * 
 * @param Stepper_t* stepper - the stepper to set the motor parameters
 * @returns void
 */
void setStepper(Stepper_t* stepper, Stepper_t* stepper1) {
	stepper->i2cBus.i2c = stepper1->i2cBus.i2c;
	stepper->i2cAddress.value = stepper1->i2cAddress.value;
    stepper->icType.value = stepper1->icType.value;
	stepper->iRun.value = stepper1->iRun.value;
    stepper->iHoldOn = stepper1->iHoldOn;
    stepper->iHold.value = stepper1->iHold.value;
	stepper->vMin.value = stepper1->vMin.value;
	stepper->vMax.value = stepper1->vMax.value;
	stepper->stepMode.value = stepper1->stepMode.value;
	stepper->rotationDirection.value = stepper1->rotationDirection.value;
}

/**
 * get the motor parameters of the stepper
 * @param Stepper_t* stepper - the stepper to get the motor parameters
 * @returns Stepper_t* - the stepper with the motor parameters
 */
Stepper_t* getStepper(Stepper_t* stepper) {
	return stepper;
}


// define prototype structure for the stepper
const Stepper_t stepper = {
    .icType = {
        .name = "icType",
        .description = "0 unknown, 1 TMC222 signature, 2 AMIS30624",
        .get = getICType,
    },
	.i2cBus = { 
		// do not define default .value here, because the user has to
		.name = i2cBusName,
		.description = i2cBusDescription,
		.set = setI2CBus,
		.get = getI2CBus,
	},
	.i2cAddress = {
		// do not define default .value here, because the user has to
		.name = i2cAddressName,
		.description = i2cAddressDescription,
		.set = setI2CAddress,
		.get = getI2CAddress,
	},
	.iRun = {
		// do not define default .value here, because the user has to
		.name = iRunName,
		.description = iRunDescription,
		.set = setIRun,
		.get = getIRun,
	},
	.iHold = {
		// do not define default .value here, because the user has to
		.name = iHoldName,
		.description = iHoldDescription,
		.set = setIHold,
		.get = getIHold,
	},
	.vMin = {
		// do not define default .value here, because the user has to
		.name = vMinName,
		.description = vMinDescription,
		.set = setVMin,
		.get = getVMin,
	},
	.vMax = {
		// do not define default .value here, because the user has to
		.name = vMaxName,
		.description = vMaxDescription,
		.set = setVMax,
		.get = getVMax,
	},
	.stepMode = {
		// do not define default .value here, because the user has to
		.name = stepModeName,
		.description = stepModeDescription,
		.set = setStepMode,
		.get = getStepMode,
	},
	.rotationDirection = {
		// do not define default .value here, because the user has to
		.name = rotationDirectionName,
		.description = rotationDirectionDescription,
		.set = setRotDir,
		.get = getRotDir,
	},
	.acceleration = {
		// do not define default .value here, because the user has to
		.name = accelerationName,
		.description = accelerationDescription,
		.set = setAccel,
		.get = getAccel,
	},
	.accelerationShape = {
		.value = 0x0,
		.name = accelerationShapeName,
		.description = accelerationShapeDescription,
		.set = setAccelShape,
		.get = getAccelShape,
	},
	.position = {
		// do not define default .value here, because the user has to
		.name = positionName,
		.description = positionDescription,
	},
	.securePosition = {
		.value = 0b0000001100000000, // = 0x300
		// do not define default .value here, because the user has to
		.name = securePositionName,
		.description = securePositionDescription,
		.set = setSecPos,
		.get = getSecPos,
	},
	.pwmFrequency = {
		.value = 0x0,
		.name = pwmFrequencyName,
		.description = pwmFrequencyDescription,
		.set = setPWMFrequency,
		// no get method because the value is not available
	},
	.pwmJitter = {
		.value = 0x0,
		.name = pwmJitterName,
		.description = pwmJitterDescription,
		.set = setPWMJitter,
		.get = getPWMJitter,
	},
	.relativeMotionThreshold = {
		.value = 0x0, // = relative motion detection disable
		.name = relativeMotionThresholdName,
		.description = relativeMotionThresholdDescription,
		.set = setRelativeMotionThreshold,
		.get = getRelativeMotionThreshold,
	},
	.get = getStepper,
	.set = setStepper,
};

/** Example main used with two Stepper motors
 *
 *
 #define i2cAddr_motL 0x61
 #define i2cAddr_motR 0x60
 int main() {
 	struct Stepper StepL, StepR;
 	const uint8_t iHold = 5;

	// StepL.init(... 						iRun,	iHold, 	vMin,  	vMax, 	stepMode, rotDir, acceleration, securePosition)
 	StepperInit(&StepL, i2c, i2cAddr_motL, 	10, 	1,  	2, 		8, 		3, 			1, 		2,			 0);
	StepperInit(&StepR, i2c, i2cAddr_motR, 	10, 	1,  	2, 		8, 		3, 			1, 		2,			 0);

	stepper.iHold.set(&StepL, iHold);

   	int16_t PosL = 20;
    StepperSetPos(StepL, PosL);

    stepper.copy(&StepL, &StepR);
    printf("Description: %s \n", StepL.i2cBus.description);
	printf("Description: %s \n", StepL.i2cAddress.description);

 	// Assign a value to the string using the strcpy function
 	strcpy(StepL.i2cBus.description, "Some text");
	strcpy(StepL.i2cAddress.description, "Some other text");
 	return 0;
 }
 */
