//****************************************************
//重要提示：SDA、SCL一定要配置为开漏输出模式
//****************************************************

#include "main.h"            /* STM32L0 HAL */
#include "virtual_iic.h"

#define REPEAT_CHK_ACK_NUM		8
//#define IIC_DEBUG

#define Set_SCL_H()		HAL_GPIO_WritePin(IIC->SCL_Port, IIC->SCL_Pin, GPIO_PIN_SET)
#define Set_SCL_L()		HAL_GPIO_WritePin(IIC->SCL_Port, IIC->SCL_Pin, GPIO_PIN_RESET)
#define Set_SDA_H()		HAL_GPIO_WritePin(IIC->SDA_Port, IIC->SDA_Pin, GPIO_PIN_SET)   //应使用SDA浮空接收状态输出高电平
#define Set_SDA_L()		HAL_GPIO_WritePin(IIC->SDA_Port, IIC->SDA_Pin, GPIO_PIN_RESET)
#define Read_SDA()		HAL_GPIO_ReadPin(IIC->SDA_Port, IIC->SDA_Pin)

/******************************************************************************/
/*     IIC master protocol emulation using GPIO								  */ 
/******************************************************************************/
/**
 * @brief Empty Loop for Delay
 * 
 * @param count 
 */
void DelayUs(uint16_t count)  //us延时函数，DelayUs(5)即为延时5us
{
	// 本工程系统时钟 4MHz(HSI16/4 直供，见 SystemClock_Config)。4MHz 下
	// 一次空循环迭代约 2us，理论需 count/2 次。为避免小值(如 DelayUs(1))
	// 截断成 0、且软件 I2C 只可偏慢不可偏快，取 count/2+1(略偏长，时序绝不缩短)。
	// 若改动主频，此处系数必须同步重算，否则三路软件 I2C 会超速失效。
	uint16_t i;
	for (i = 0; i < count / 2 + 1; i++)
	{};
}

void Delay_ms(uint16_t ms_value) //ms延时函数，Delay_ms(5)即为延时5ms
{
	while(ms_value--)
		DelayUs(1000);
}

/**
 * @brief Initial virtual IIC Port and Pins
		SCL:P0.11   SDA:P0.14
	This function should modified according to the CPU type
	since the low level hardward drivers are required.
 * 
 * @param IIC 
 */
void Virtual_I2C_Init(VIIC_Port *IIC)
{
	GPIO_InitTypeDef GPIO_InitStruct;

	// 纯 GPIO 位带模拟 I2C，无需触碰硬件 I2C 外设。

	// Initial virtual IIC port and pin
	if (IIC->SCL_Port == IIC->SDA_Port)  //如果SCL和SDA使用同一端口上的两个引脚
	{
		HAL_GPIO_DeInit(IIC->SCL_Port, IIC->SCL_Pin | IIC->SDA_Pin);
		HAL_GPIO_WritePin(IIC->SCL_Port, IIC->SCL_Pin | IIC->SDA_Pin, GPIO_PIN_SET);
	}else{                               //如果SCL和SDA使用不同端口上的引脚
		HAL_GPIO_DeInit(IIC->SCL_Port, IIC->SCL_Pin);
		HAL_GPIO_DeInit(IIC->SDA_Port, IIC->SDA_Pin);
		HAL_GPIO_WritePin(IIC->SDA_Port, IIC->SDA_Pin, GPIO_PIN_SET);
		HAL_GPIO_WritePin(IIC->SCL_Port, IIC->SCL_Pin, GPIO_PIN_SET);
	}

	/*Configure GPIO pin : SDA_s_Pin */  //SDA配置为开漏模式
	GPIO_InitStruct.Pin   = IIC->SDA_Pin;
	GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
	GPIO_InitStruct.Pull  = GPIO_PULLUP;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(IIC->SDA_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : SCL_s_Pin */  //SCL配置为开漏模式
	GPIO_InitStruct.Pin   = IIC->SCL_Pin;
	GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_OD;
	GPIO_InitStruct.Pull  = GPIO_PULLUP;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(IIC->SCL_Port, &GPIO_InitStruct);

	Set_SCL_H();  //初始化时，必须初始化为高电平状态
	Set_SDA_H();  //初始化时，必须初始化为高电平状态
	              // 如果是IO方向需要切换的单片机，此处添加将SDA设置为浮空输入的代码
}

/**
 * @brief Disbale Initial virtual IIC Port and Pins
		SCL:P0.11   SDA:P0.14
	This function should modified according to the CPU type
	since the low level hardward drivers are required.
 * 
 * @param IIC 
 */
void Virtual_I2C_DeInit(VIIC_Port *IIC)
{
	GPIO_InitTypeDef GPIO_InitStruct;
	
	/*Configure GPIO pin : SDA_s_Pin */
	GPIO_InitStruct.Pin   = IIC->SDA_Pin;
	GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(IIC->SDA_Port, &GPIO_InitStruct);

	/*Configure GPIO pin : SCL_s_Pin */
	GPIO_InitStruct.Pin   = IIC->SCL_Pin;
	GPIO_InitStruct.Mode  = GPIO_MODE_INPUT;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_MEDIUM;
	HAL_GPIO_Init(IIC->SCL_Port, &GPIO_InitStruct);

}


/**
 * @brief Generate start symbol for IIC protocol
 * 
 * @param IIC 
 */
static void Start(VIIC_Port *IIC) //发送开始条件函数
{
	Set_SDA_H(); // SDA = 1
	Set_SCL_H(); // SCL = 1		 
	DelayUs(5);
	Set_SDA_L(); // SDA = 0 如果是IO方向需要切换的单片机，此处添加将SDA设置为输出的代码
	DelayUs(5);
	Set_SCL_L(); // SCL = 0
}
/**
 * @brief Generate stop symbol for IIC protocol
 * 
 * @param IIC 
 */
static void Stop(VIIC_Port *IIC)  //发送停止条件函数
{
	Set_SDA_L(); //SDA=0 如果是IO方向需要切换的单片机，此处添加将SDA设置为输出的代码
	DelayUs(5);
	Set_SCL_H(); //SCL=1
	DelayUs(5);
	Set_SDA_H(); //SDA=1 如果是IO方向需要切换的单片机，此处添加将SDA设置为浮空输入的代码
	DelayUs(5);
}
/**
 * @brief IIC master check ACK from slave
 * 
 * @param IIC 
 * @return uint8_t 
 */
static uint8_t Check_ACK(VIIC_Port *IIC)  //主机接收ACK信号函数
{
	uint8_t ack;
	uint8_t i;
	Set_SCL_H();
	for (i=0; i<REPEAT_CHK_ACK_NUM ; i++)
	{
		if (Read_SDA() == 0UL)
		{
			ack = 0;
			break;
		}
		else
		{
			ack = 1;
		}
	}
	DelayUs(5);
	Set_SCL_L();
	DelayUs(5);
	return ack;
}
/**
 * @brief IIC master send ACK
 * 
 * @param IIC 
 */
static void Send_ACK(VIIC_Port *IIC) //主机发送ACK信号
{
	Set_SDA_L();  //如果是IO方向需要切换的单片机，此处添加将SDA设置为输出的代码 
	DelayUs(5);
	Set_SCL_H();
	DelayUs(5);
	Set_SCL_L();
	Set_SDA_H(); //如果是IO方向需要切换的单片机，此处添加将SDA设置为浮空输入的代码。
}
/**
 * @brief IIC master send NACK
 * 
 * @param IIC 
 */
static void Send_NOACK(VIIC_Port *IIC) //主机发送NACK信号
{
	Set_SDA_H();
	DelayUs(5);
	Set_SCL_H();
	DelayUs(5);
	Set_SCL_L();
}
/**
 * @brief IIC master send a byte of data
 * 
 * @param IIC 
 * @param byte 
 */
static void SendByte(VIIC_Port *IIC, uint8_t byte)
{
	uint8_t i = 0;
	
	for (i=0; i<8; i++)
	{
		if (byte & (0x80 >> i))
		{
			if(i==0) //如果是发送首位数据
			{
				// 如果是IO方向需要切换的单片机，此处添加将SDA设置为浮空输入的代码
			}
			Set_SDA_H();
			DelayUs(5);
		    Set_SCL_H();
		    DelayUs(5);
		    Set_SCL_L();
		    DelayUs(5); 	// this delay ensure enough hold time
		}
		else
		{        
			Set_SDA_L();  // 如果是IO方向需要切换的单片机，此处添加将SDA设置为输出的代码			             
			DelayUs(5);
		    Set_SCL_H();
		    DelayUs(5);
		    Set_SCL_L();
			DelayUs(5); 	// this delay ensure enough hold time
			if((i>=7)||(byte & (0x80 >> (i+1))))     //如果是最后一位数据或下一个数据位为高，则应修改SDA为浮空输入
			{
			    // 如果是IO方向需要切换的单片机，此处添加将SDA设置为浮空输入的代码
			}
		}
	}
}
/**
 * @brief IIC master receive a byte of data
 * 
 * @param IIC 
 * @return uint8_t 
 */
static uint8_t ReceiveByte(VIIC_Port *IIC)
{
	uint8_t i   = 0;
	uint8_t rbyte = 0;
	for (i=0; i<8; i++)
	{
		DelayUs(5);
		Set_SCL_H();
		DelayUs(5);
		if ((Read_SDA()) != 0UL)
		{
			rbyte |= (0x80 >> i);
		}
		Set_SCL_L();
	}
	return rbyte;
}

/**
 * @brief IIC master perform write opertion at specific address
 * 
 * @param IIC 
 * @param address 
 * @param buf 
 * @param count 
 * @return uint8_t 
 */
  /*主机写多字节数据函数
 参数含义：
 *IIC：I2C端口
 address：I2C从器件8位地址，读写位固定为0
 *buf：写入数据缓冲
 count：写入字节数
 返回值：1为从机寻址无应答，2为写入数据无应答，0为写入成功
 */
uint8_t Virtual_I2C_Master_Transmit(VIIC_Port *IIC, uint8_t address, uint8_t *buf, uint8_t count)
{
	// Prepare IIC address with read bit 0
	address &= 0xFE;

	// IIC master send Start symbol
	Start(IIC);
	DelayUs(1);

	// IIC master Send IIC address and read bit, check ACK
	SendByte(IIC, address);
	DelayUs(5);
	if (Check_ACK(IIC))
	{
#ifdef IIC_DEBUG
		printf("Transmit error ,address =:0x %x\r\n",address);
#endif
		Stop(IIC);
		return 1;
	}

	// IIC master Send data bytes & check ACK
	while (count)
	{
		SendByte(IIC, *buf);
		DelayUs(5);
		if (Check_ACK(IIC))
		{
#ifdef IIC_DEBUG
			printf("0x %x\r\n",*buf);
#endif
			Stop(IIC);
			return 2;
		}
		buf++;
		count--;
	}
	Stop(IIC);
	return 0;
}

/**
 * @brief IIC master perform read operation at specific operation
 * 
 * @param IIC 
 * @param address 
 * @param buf 
 * @param count 
 * @return uint8_t 
 */
 /*主机接收多字节数据函数
 参数含义：
 *IIC：I2C端口
 address：I2C从器件8位地址，读写位固定为0
 *buf：接收数据缓冲
 count：接收字节数
 返回值：1为接收失败，0为接收成功
 */
uint8_t Virtual_I2C_Master_Receive(VIIC_Port *IIC, uint8_t address, uint8_t *buf, uint8_t count)
{
	// Prepare IIC address with read bit 0
	address |= 0x01;

	// IIC master send Start symbol
	Start(IIC);
	DelayUs(1);

	// IIC master Send IIC address and read bit, check ACK
	SendByte(IIC, address);
	DelayUs(5);
	if (Check_ACK(IIC))
	{
#ifdef IIC_DEBUG
		printf("Receive error ,address =: 0x %x\r\n",address);
#endif
		Stop(IIC);
		return 1;
	}

	// IIC master Send data bytes & check ACK
	while (count)
	{
		*buf = ReceiveByte(IIC);
		if (count != 1)
		{
			Send_ACK(IIC);
		}
		else
		{
			Send_NOACK(IIC);
		}
		buf++;
		count--;
	}
	Stop(IIC);
	return 0;
}
/************************ (C) COPYRIGHT JHM Co. Ltd  *****END OF FILE****/
