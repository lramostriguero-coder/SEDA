#include <lpc17xx.h>
#include "i2c_lpc17xx.h"


uint16_t addr= 0x44; 
uint16_t command= 0x2416; 
uint16_t temp = 0x0;
uint16_t hum = 0x0;
uint8_t CRC_temp;
uint8_t CRC_hum;

float rh, t;

void decod(uint16_t temp, uint16_t hum)
{
	
	rh = (float)(100.0*hum/65535.0);
	t = (float)(175.0*temp/65535.0 -45.0);
}


int main ()
{	unsigned int i;    

	
	I2CSendAddr(addr, 0);	// Enviar direccion de escalvo y escribir en esclavo
	I2CSendByte((command >> 8)&0xFF);	// Enviar MSB de comando
	I2CSendByte((command)&0xFF);			// Enviar LSB de comando
	I2CSendStop();	// Terminar comunicacion
	
	for(i=0;i<400000;i++); 			// Esperar a que el escalvo complete la conversion (low repeteability -> tmax = 4ms)
	I2CSendAddr(addr, 1);				// Start para leer escalvo
	
	temp = (uint16_t)(I2CGetByte(0)<<8);		// MSB medida temperatura
	temp |= I2CGetByte(0);	// LSB medida temperatura
	CRC_temp = I2CGetByte(0);		// CRC temperatura
	
	hum = (uint16_t)(I2CGetByte(0)<<8);
	hum |= I2CGetByte(0);	
	CRC_hum = I2CGetByte(1);
	
	I2CSendStop();
	
	decod(temp, hum);
	
	while (1){}
}
