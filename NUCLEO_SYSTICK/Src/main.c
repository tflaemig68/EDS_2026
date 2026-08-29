/**
 * Projekt Kap09-SysTick-04
 * ========================
 *
 * Das Beispiel zeigt die Nutzung des Timer-Systick
 * es können verschiedene Software Time genutzt werden und
 * die Zeit-Basis per InterruptHandler mit eigenenm Code ergänzt werden.
 *
 *
 * unterscheidet sich von Kap09-Systick-03 darin, dass hier die
 * Funktion systickUpdateTimerList() (bzw. in der Bare-Metal-Version
 * SYSTICKUpdateTimerList()) eingefuehrt wird.
 *
 */


#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>         // Erforderlich wegen size_t

/**
 * Kommentar in Zeile 19 entfernen, wenn Sie die MCAL testen möchten.
 */

#include <mcalSysTick.h>
#include <mcalGPIO.h>


// Das Toggeln dieses Flags ersetzt die Korrektur von Timer-Variablen!
bool     timerTrigger = false;



#define SysTIMEms_red      700
#define SysTIMEms_green    490
#define SysTIMEms_blue	7


#define 	LED_GPIO		GPIOB
#define 	LED_red			PIN3
#define		LED_green		PIN4
#define		LED_blue		PIN10
#define 	Bit_red			(unsigned int) 1
#define		Bit_blue		(unsigned int) 2
#define		Bit_green		(unsigned int) 4


/* Die Funktion SysTick_UserHandler(void) kann mit eigenem Code so ergänzt werden, das mit jedem SysTick-Timer
 * per Interrupt das aktuelle Programm unterbrochen wird.
 * es ist dringend selbst darauf zu achten, das die gesamte Routine eine hinreichend kurze Laufzeit hat,
 * so dass vor der erneuten Auslösung des Interrupts alles abgearbeite sein muss und der return erfolgt
 *
 */
void SysTick_UserHandler(void)
{
	 gpioTogglePin(LED_GPIO, LED_blue);
}

int main(void)
{
    uint32_t Timer1 = 0UL;
    uint32_t Timer2 = 0UL;

    // Dies ist das Array, das die Adressen aller Timer-Variablen enthaelt.
    // Auch die Groesse des Arrays wird berechnet.
    uint32_t *timerList[] = { &Timer1, &Timer2 /*, weitere Timer */ };
    size_t    arraySize = sizeof(timerList)/sizeof(timerList[0]);


    // einstellen des Basis-Takt
    uint32_t SYSTICK_BASE = SYSTICK_1MS/SysTIMEms_blue;		// BasisTakt 1ms * 7

    // Berechnung der TickTimer als Vielfasches des BasisTaktes
    uint32_t SYSTICK_red = SysTIMEms_red/SysTIMEms_blue;
    uint32_t SYSTICK_green = SysTIMEms_green/SysTIMEms_blue;

    // Konfiguration des SysTick-Timers

    systickInit(SYSTICK_BASE);

    // Konfiguration von GPIOA, Pin0 und Pin1
    gpioSelectPort(LED_GPIO);
    gpioSelectPinMode(LED_GPIO, LED_red, OUTPUT);
    gpioSetOutputType(LED_GPIO, LED_red	, PUSHPULL);
    gpioSelectPushPullMode(LED_GPIO, LED_red, PULLUP);

    gpioSelectPinMode(LED_GPIO, LED_green, OUTPUT);
    gpioSetOutputType(LED_GPIO, LED_green, PUSHPULL);
    gpioSelectPushPullMode(LED_GPIO, LED_green, PULLUP);

    gpioSelectPinMode(LED_GPIO, LED_blue, OUTPUT);
    gpioSetOutputType(LED_GPIO, LED_blue, PUSHPULL);
    gpioSelectPushPullMode(LED_GPIO, LED_blue, PULLUP);

    while (1)
    {

        if (true == timerTrigger)
        {
            systickUpdateTimerList((uint32_t *) timerList, arraySize);
        }

        if (isSystickExpired(Timer1))
        {
            gpioTogglePin(LED_GPIO, LED_red);
            systickSetTicktime(&Timer1, SYSTICK_red);
        }

        if (isSystickExpired(Timer2))
        {
            gpioTogglePin(LED_GPIO, LED_green);
            systickSetTicktime(&Timer2, SYSTICK_green);
        }
     }
}


