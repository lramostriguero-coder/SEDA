#include <lpc17xx.h>
#include "i2c_lpc17xx.h"

#define POLYNOMIAL 0x131 // P(x) = x^8 + x^5 + x^4 + 1 = 100110001

uint16_t addr= 0x44; 
uint16_t command= 0x2416; 
uint16_t temp = 0x0;
uint16_t hum = 0x0;
uint8_t CRC_temp;
uint8_t CRC_hum;

float rh, t;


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


void decod(uint16_t temp, uint16_t hum)
{
	
	rh = (float)(100.0 * hum / 65535.0);
	t = (float)(175.0 * temp / 65535.0 -45.0);
}


int main ()
{	
	unsigned int i; 
	uint8_t crc_ok;
	uint8_t dtemp[2], dhum[2];
	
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
	
	dtemp[0] = temp >> 8;
	dtemp[1] = temp & 0xFF;
	dhum[0] = hum >> 8;
	dhum[1] = hum & 0xFF;
	if(SHT31_CalcCrc(dtemp, 2) == CRC_temp && SHT31_CalcCrc(dhum, 2) == CRC_hum)
	{
		crc_ok = 1;
		decod(temp, hum);
	}
	else crc_ok = 0;
		
	while (1){}
}
