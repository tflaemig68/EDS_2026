#ifndef GRAPHICS_H_
#define GRAPHICS_H_

/**
 ******************************************************************************
 * @file	graphics.h
 * @author	Prof Flaemig <https://github.com/tflaemig68/>
 * @brief	TFT Graphics V1.2
 * @date	Aug 2026
 ******************************************************************************
 * @attention Graphic function for TFT Display
 * @attention This software is licensed based on CC BY-NC-SA 4.0
 *
 ******************************************************************************
 */

#include <stdint.h>
#define _TFTX 160
#define _TFTY 128


// ******************** Predeclare Oszi Type ********************
typedef struct ScopeFrame Scope_t;

/**
* @brief Scope Frame Structure to display a fast 2 Channel Oszi
* using C with a struct as OOP (object oriented program) style
*/
struct ScopeFrame
{
	int16_t PosX;		//! Oszi X-Position on TFT Display for Oszi X = Zero default: 0
	int16_t PosY;		//! Oszi Y-Position on TFT Display for Oszi Y = Zero default: 73
	int16_t AmpY;		//! Oszi Y-Amplitude on TFT Display for Oszi Amplitude default: 47
	int16_t TimeX;		//! Oszi Time Length on TFT Display for Oszi  default: 159 (maximum)
	int16_t TimePos;	//! Current Time Pos
	uint16_t ColBG; 	//! BackgroundColor default: tft_GREY;
	uint16_t ColA; 		//! Color of A Channel Line default: tft_YELLOW;
	uint16_t ColB;  	//! Color of A Channel Line default: tft_MAGENTA;
	void (*init)(Scope_t*, int16_t, int16_t, int16_t, int16_t, uint16_t, uint16_t, uint16_t);  //!< Initialize Oszi
	int16_t (*run)(Scope_t*, float*);   				//!< run Oszi with Input float AB[2]
};

/**
* @brief reference to the prototype of Scope_t
*/
extern const Scope_t Scope;


#endif /* GRAPHICS_H_ */
