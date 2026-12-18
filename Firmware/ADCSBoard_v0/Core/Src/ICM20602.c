/**
 * @brief ICM20602 structure definition.
 */

#include "ICM20602.h"
#include "spi.h"

Struct_ICM20602 ICM20602;
int32_t gyro_x_offset, gyro_y_offset, gyro_z_offset; // To remove offset

uint8_t ICM20602_Readbyte(uint8_t reg_addr, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
	uint8_t addr = reg_addr | 0x80;
	uint8_t val = 0x00;
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_RESET); // chip-select activate
	if (HAL_SPI_GetState(hspi) == HAL_SPI_STATE_READY){
		HAL_SPI_Transmit(hspi, &addr, 1, 500);
		HAL_SPI_Receive(hspi, &val, 1, 500);
    }
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_SET); // chip-select deactivate
    return val;
}

void ICM20602_Readbytes(uint8_t reg_addr, uint8_t len, uint8_t* data, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
    uint8_t addr = reg_addr | 0x80;
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_RESET); // chip-select activate
	if (HAL_SPI_GetState(hspi) == HAL_SPI_STATE_READY){
		HAL_SPI_Transmit(hspi, &addr, 1, HAL_MAX_DELAY);
		HAL_SPI_Receive(hspi, data, len, HAL_MAX_DELAY);
	}
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_SET); // chip-select deactivate
}

void ICM20602_Writebyte(uint8_t reg_addr, uint8_t val, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
    uint8_t addr = reg_addr & 0x7F;
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_RESET); // chip-select activate
	if (HAL_SPI_GetState(hspi) == HAL_SPI_STATE_READY){
		HAL_SPI_Transmit(hspi, &addr, 1, 500);
		HAL_SPI_Transmit(hspi, &val, 1, 500);
	}
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_SET); // chip-select deactivate
}

void ICM20602_Writebytes(uint8_t reg_addr, uint8_t len, uint8_t* data, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
    uint8_t addr = reg_addr & 0x7F;
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_RESET); // chip-select activate
    
	if (HAL_SPI_GetState(hspi) == HAL_SPI_STATE_READY){
		HAL_SPI_Transmit(hspi, &addr, 1, HAL_MAX_DELAY);
		HAL_SPI_Transmit(hspi, data, len, HAL_MAX_DELAY);
	}
    HAL_GPIO_WritePin(nCS_Port, nCS_Pin, GPIO_PIN_SET); // chip-select activate
}

/* Function to enable necessary bits in POWER MANAGEMENT 1 register */
void enable_power_management(SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin) {
	uint8_t pm1_data = ICM20602_Readbyte(PWR_MGMT_1, hspi, nCS_Port, nCS_Pin);
	pm1_data &= ~SLEEP_BIT; // Clear SLEEP_BIT to exit sleep mode
	ICM20602_Writebyte(PWR_MGMT_1, pm1_data, hspi, nCS_Port, nCS_Pin);

	// Reset ICM20602
	// PWR_MGMT_1 0x6B
	ICM20602_Writebyte(PWR_MGMT_1, 0x80, hspi, nCS_Port, nCS_Pin); //Reset ICM20602
	HAL_Delay(50);

	// PWR_MGMT_1 0x6B
	ICM20602_Writebyte(PWR_MGMT_1, 0x01, hspi, nCS_Port, nCS_Pin); // Enable Temperature sensor(bit4-0), Use PLL(bit2:0-01)
	HAL_Delay(50);
}

int ICM20602_Initialization(SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
	enable_power_management(hspi, nCS_Port, nCS_Pin);
	HAL_Delay(50);	

	uint8_t who_am_i = 0;
	// check WHO_AM_I (0x75), If you get 0xFF or 0x00, your SPI is not working (miswiring, wrong CS, etc).
	who_am_i = ICM20602_Readbyte(WHO_AM_I, hspi, nCS_Port, nCS_Pin); 

	// recheck
	if(who_am_i != 0x12)
	{
		who_am_i = ICM20602_Readbyte(WHO_AM_I, hspi, nCS_Port, nCS_Pin); // check again WHO_AM_I (0x75)

		if (who_am_i == 0x00 || who_am_i == 0xFF)
			return 1; //ERROR
			
		if (who_am_i != 0x12){
			// Invalid Chip ID 
			//return 1; //ERROR
		}
	}
	return 0;
	// Reset ICM20602
	// PWR_MGMT_1 0x6B
	ICM20602_Writebyte(PWR_MGMT_1, 0x80, hspi, nCS_Port, nCS_Pin); //Reset ICM20602
	HAL_Delay(50);

	// PWR_MGMT_1 0x6B
	ICM20602_Writebyte(PWR_MGMT_1, 0x01, hspi, nCS_Port, nCS_Pin); // Enable Temperature sensor(bit4-0), Use PLL(bit2:0-01)
	HAL_Delay(50);

	// PWR_MGMT_2 0x6C
	// ICM20602_Writebyte(PWR_MGMT_2, 0x38, hspi, nCS_Port, nCS_Pin); // Disable Acc(bit5:3-111), Enable Gyro(bit2:0-000)
	ICM20602_Writebyte( PWR_MGMT_2, 0x00, hspi, nCS_Port, nCS_Pin); // Enable Acc(bit5:3-000), Enable Gyro(bit2:0-000)
	HAL_Delay(50);
	
	// set sample rate to 1000Hz and apply a software filter
	ICM20602_Writebyte(SMPLRT_DIV, 0x00, hspi, nCS_Port, nCS_Pin);
	HAL_Delay(50);
	
	// Gyro DLPF Config
	ICM20602_Writebyte(CONFIG, 0x00, hspi, nCS_Port, nCS_Pin); // Gyro LPF fc 250Hz(bit2:0-000)
	//ICM20602_Writebyte(CONFIG, 0x05, chip_id); // Gyro LPF fc 20Hz(bit2:0-100) at 1kHz sample rate
	HAL_Delay(50);

	// GYRO_CONFIG 0x1B
	ICM20602_Writebyte(GYRO_CONFIG, 0x18, hspi, nCS_Port, nCS_Pin); // Gyro sensitivity 2000 dps(bit4:3-11), FCHOICE (bit1:0-00)
	HAL_Delay(50);

	// ACCEL_CONFIG 0x1C
	ICM20602_Writebyte(ACCEL_CONFIG, 0x18, hspi, nCS_Port, nCS_Pin); // Acc sensitivity 16g
	HAL_Delay(50);
	
	// ACCEL_CONFIG2 0x1D
	ICM20602_Writebyte(ACCEL_CONFIG2, 0x03, hspi, nCS_Port, nCS_Pin); // Acc FCHOICE 1kHz(bit3-0), DLPF fc 44.8Hz(bit2:0-011)
	HAL_Delay(50);
	
	// Enable Interrupts when data is ready
	ICM20602_Writebyte(INT_ENABLE, 0x01, hspi, nCS_Port, nCS_Pin); // Enable DRDY Interrupt
	HAL_Delay(50);
	
	// Remove Gyro X offset
//	ICM20602_Writebyte( XG_OFFS_USRH, offset_x>>8, chip_id );	// gyro x offset high byte
//	ICM20602_Writebyte( XG_OFFS_USRL, offset_x, chip_id );	// gyro x offset low byte
//	
//	// Remove Gyro Y offset
//	ICM20602_Writebyte( YG_OFFS_USRH, offset_y>>8, chip_id );	// gyro y offset high byte
//	ICM20602_Writebyte( YG_OFFS_USRL, offset_y, chip_id );	// gyro y offset low byte
//	
//	// Remove Gyro Z offset
//	ICM20602_Writebyte( ZG_OFFS_USRH, offset_z>>8, chip_id );	// gyro z offset high byte
//	ICM20602_Writebyte( ZG_OFFS_USRL, offset_z, chip_id );	// gyro z offset low byte

	short accel[3];
	short gyro[3];
	ICM20602_Get6AxisRawData(accel, gyro, hspi, nCS_Port, nCS_Pin);
	if(accel[0]!=-1 || accel[1]!=-1 || accel[2]!=-1 || gyro[0]!=-1 || gyro[1]!=-1 || gyro[2]!=-1)
		return 0; //OK
	else
		return 1; //NOK
}

void ICM20602_Get6AxisRawData(short* accel, short* gyro, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
	unsigned char data[14];
	ICM20602_Readbytes(ACCEL_XOUT_H, 14, data, hspi, nCS_Port, nCS_Pin);
	
	accel[0] = (data[0] << 8) | data[1];
	accel[1] = (data[2] << 8) | data[3];
	accel[2] = (data[4] << 8) | data[5];

	gyro[0] = ((data[8] << 8) | data[9]);
	gyro[1] = ((data[10] << 8) | data[11]);
	gyro[2] = ((data[12] << 8) | data[13]);
}

void ICM20602_Get3AxisGyroRawData(short* gyro, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
	unsigned char data[6];
	ICM20602_Readbytes(GYRO_XOUT_H, 6, data, hspi, nCS_Port, nCS_Pin);
	
	gyro[0] = ((data[0] << 8) | data[1]);
	gyro[1] = ((data[2] << 8) | data[3]);
	gyro[2] = ((data[4] << 8) | data[5]);
}

void ICM20602_Get3AxisAccRawData(short* accel, SPI_HandleTypeDef *hspi, GPIO_TypeDef *nCS_Port, uint16_t nCS_Pin)
{
	unsigned char data[6];
	ICM20602_Readbytes(ACCEL_XOUT_H, 6, data, hspi, nCS_Port, nCS_Pin);
	
	accel[0] = ((data[0] << 8) | data[1]);
	accel[1] = ((data[2] << 8) | data[3]);
	accel[2] = ((data[4] << 8) | data[5]);
}
