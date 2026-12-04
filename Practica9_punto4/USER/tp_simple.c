#include <lpc17xx.h>
#include "i2c_lpc17xx.h"
 
#define Fpclk 25e6			// Fcpu/4 (defecto después del reset)
#define T_SHT31 0.5			// Periodo de interrupción del Timer 3 (s)
#define POLYNOMIAL 0x131	// P(x) = x^8 + x^5 + x^4 + 1
 
uint16_t addr= 0x44;
uint16_t command= 0x2416;
uint16_t temp = 0x0;
uint16_t hum = 0x0;
uint8_t CRC_temp;
uint8_t CRC_hum;
uint8_t crc_ok;				// 1 = medidas válidas, 0 = error de CRC
 
float rh, t;
 
// P4: flags activados por el Timer 3
uint8_t fase_sht31 = 0;		// 0 = toca disparar, 1 = toca leer
uint8_t flag_disparo = 0;
uint8_t flag_lectura = 0;
 
void decod(uint16_t temp, uint16_t hum)
{
	rh = (float)(100.0*hum/65535.0);
	t = (float)(175.0*temp/65535.0 -45.0);
}
 
// Calcula el CRC-8 de los datos (función dada en el enunciado)
static uint8_t SHT31_CalcCrc(uint8_t *data, uint8_t nbrOfBytes)
{
	uint8_t bit; // bit mask
	uint8_t crc = 0xFF; // calculated checksum
	uint8_t byteCtr; // byte counter
	
	// calculates 8-Bit checksum with given polynomial
	for(byteCtr = 0; byteCtr < nbrOfBytes; byteCtr++)
	{
		crc ^= (data[byteCtr]);
		for(bit = 8; bit > 0; --bit)
		{
			if(crc & 0x80) crc = (crc << 1) ^ POLYNOMIAL;
			else crc = (crc << 1);
		}
	}
	
	return crc;
}
 
// Envía el comando de disparo único al sensor
void SHT31_disparo(void)
{
	I2CSendAddr(addr, 0);				// Dirección del esclavo + escritura
	I2CSendByte((command >> 8)&0xFF);	// MSB del comando
	I2CSendByte((command)&0xFF);		// LSB del comando
	I2CSendStop();
}
 
// Lee la medida, comprueba el CRC y convierte a °C y %RH
void SHT31_lectura(void)
{
	uint8_t d_temp[2], d_hum[2];
 
	I2CSendAddr(addr, 1);				// Dirección del esclavo + lectura
	temp = (uint16_t)(I2CGetByte(0)<<8);	// MSB temperatura
	temp |= I2CGetByte(0);				// LSB temperatura
	CRC_temp = I2CGetByte(0);			// CRC temperatura
	hum = (uint16_t)(I2CGetByte(0)<<8);	// MSB humedad
	hum |= I2CGetByte(0);				// LSB humedad
	CRC_hum = I2CGetByte(1);			// CRC humedad (último byte -> NACK)
	I2CSendStop();
 
	d_temp[0] = temp >> 8;
	d_temp[1] = temp & 0xFF;
	d_hum[0]  = hum >> 8;
	d_hum[1]  = hum & 0xFF;
 
	if(SHT31_CalcCrc(d_temp,2) == CRC_temp && SHT31_CalcCrc(d_hum,2) == CRC_hum){
		crc_ok = 1;
		decod(temp, hum);				// Solo se actualiza si los datos son válidos
	}
	else crc_ok = 0;
}
 
// P4: Timer 3 interrumpe cada T_SHT31 segundos
void init_TIMER3(void)
{
	LPC_SC->PCONP|=(1<<23);						// Alimentar el Timer 3
	LPC_TIM3->PR = 0x00;
	LPC_TIM3->MCR = 0x03;							// Reset TC on match e interrupcion
	LPC_TIM3->MR0 = (Fpclk*T_SHT31)-1;// Interrumpe cada 0,5 s
	LPC_TIM3->TCR = 0x02;							// Timer STOP y RESET
	LPC_TIM3->TCR = 0x01;							// Timer START
 
	NVIC_EnableIRQ(TIMER3_IRQn);
	NVIC_SetPriority(TIMER3_IRQn,3);		// Prioridad baja (solo activa flags)
}
 
// Alterna entre disparar y leer: sin esperas activas
void TIMER3_IRQHandler(void)
{
	LPC_TIM3->IR = (1<<0);			// Borrar flag interrupción
 
	if(fase_sht31 == 0){
		flag_disparo = 1;					// Semáforo: toca disparar
		fase_sht31 = 1;
	}
	else{
		flag_lectura = 1;					// Semáforo: toca leer (ya han pasado 0,5 s)
		fase_sht31 = 0;
	}
}
 
int main ()
{
	init_TIMER3();
 
	while (1){
		if(flag_disparo){
			flag_disparo = 0;
			SHT31_disparo();
		}
		if(flag_lectura){
			flag_lectura = 0;
			SHT31_lectura();
		}
	}
}