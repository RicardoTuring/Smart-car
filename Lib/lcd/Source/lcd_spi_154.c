/***
	************************************************************************************************************************************************************************************************
	*	@version V1.0
	*	@author  沧海一粟
	*	@brief   SPI驱动显示屏，屏幕控制器 ST7789
   **********************************************************************************************************************************************************************************************
   *  @description
	*
	*	实验平台：中国海洋大学 STM32F407VET6 开发板
	*
>>>>> 重要说明：
	*
	*  1.屏幕配置为16位RGB565格式
	*  2.SPI通信速度为 21MHz 
   *
>>>>> 其他说明：
	*
	*	1. 中文字库使用的是小字库，即用到了对应的汉字再去取模，用户可以根据需求自行增添或删减
	*	2. 各个函数的功能和使用可以参考函数的说明
	*
	*********************************************************************************************************************************************************************************************LXB*****
***/


#include "lcd_spi_154.h"
#include "delay.h"   // 使用工程统一的毫秒延时 Delay_ms()


static pFONT *LCD_AsciiFonts;		// 英文字体，ASCII字符集
static pFONT *LCD_CHFonts;		   // 中文字体（同时也包含英文字体）

// 因为这类SPI的屏幕，每次更新显示时，需要先配置坐标区域、再写显存，
// 在显示字符时，如果是一个个点去写坐标写显存，会非常慢，
// 因此开辟一片缓冲区，先将需要显示的数据写进缓冲区，最后再批量写入显存。
// 用户可以根据实际情况去修改此处缓冲区的大小，
// 例如，用户需要显示32*32的汉字时，需要的大小为 32*32*2 = 2048 字节（每个像素点占2字节）
uint16_t  LCD_Buff[1024];        // LCD缓冲区，16位宽（每个像素点占2字节）

struct	//LCD相关参数结构体
{
	uint32_t Color;  				//	LCD当前画笔颜色
	uint32_t BackColor;			//	背景色
   uint8_t  ShowNum_Mode;		// 数字显示模式
	uint8_t  Direction;			//	显示方向
   uint16_t Width;            // 屏幕像素长度
   uint16_t Height;           // 屏幕像素宽度	
   uint8_t  X_Offset;         // X坐标偏移，用于设置屏幕控制器的显存写入方式
   uint8_t  Y_Offset;         // Y坐标偏移，用于设置屏幕控制器的显存写入方式
}LCD;

/*****************************************************************************************
*	函 数 名: LCD_Delay
*	入口参数: a - 延时时间，单位ms
*	返 回 值: 无
*	函数功能: 简单延时函数，实现ms级的延时
*	说    明: 为了移植的简便性且对延时精度要求不高，所以不需要使用定时器做延时  依赖工程 delay.c 的 Delay_ms()，调用 SPI_LCD_Init() 前必须先执行 Delay_Init()
******************************************************************************************/

void LCD_Delay(uint32_t a)
{
	Delay_ms(a);
}


/*****************************************************************************************
*	函 数 名: LCD_GPIO_Config
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 初始化LCD的GPIO口
*	说    明: 无
******************************************************************************************/

void LCD_GPIO_Config(void)
{		
	GPIO_InitTypeDef GPIO_InitStructure;

	LCD_SPI_APBClock_Enable;	// 使能SPI时钟
	
	// 使能对应的IO口时钟
#if LCD_SPI_3WIRE
	/* 插线 5 针屏只用 CLK/DIO/CS 三根信号线，不配置 DC 和背光引脚 */
	RCC_AHB1PeriphClockCmd(GPIO_LCD_SCK_CLK | GPIO_LCD_SDA_CLK | GPIO_LCD_CS_CLK, ENABLE);
#else
	RCC_AHB1PeriphClockCmd(GPIO_LCD_SCK_CLK | GPIO_LCD_SDA_CLK | GPIO_LCD_CS_CLK | GPIO_LCD_DC_CLK| GPIO_LCD_Backlight_CLK, ENABLE);
#endif
                        
	GPIO_PinAFConfig(LCD_SCK_PORT, GPIO_LCD_SCK_PinSource, GPIO_LCD_SCK_AF);
	GPIO_PinAFConfig(LCD_SDA_PORT, GPIO_LCD_SDA_PinSource, GPIO_LCD_SDA_AF);
	
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_100MHz;
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
	
	GPIO_InitStructure.GPIO_Pin = LCD_SCK_PIN;			//初始化SCK引脚
	GPIO_Init(LCD_SCK_PORT, &GPIO_InitStructure);	

	GPIO_InitStructure.GPIO_Pin = LCD_SDA_PIN;			//初始化SDA(DIO)引脚
	GPIO_Init(LCD_SDA_PORT, &GPIO_InitStructure);		
		
		
   GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT; 		// 推挽输出	 	
   GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;	// 速度等级	
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_NOPULL;
		
	GPIO_InitStructure.GPIO_Pin = LCD_CS_PIN;				//初始化CS引脚
	GPIO_Init(LCD_CS_PORT, &GPIO_InitStructure);		
		
#if !LCD_SPI_3WIRE
  	GPIO_InitStructure.GPIO_Pin = LCD_DC_PIN;				//初始化DC引脚
	GPIO_Init(LCD_DC_PORT, &GPIO_InitStructure);	


  	GPIO_InitStructure.GPIO_Pin = LCD_Backlight_PIN;			//初始化背光引脚
	GPIO_Init(LCD_Backlight_PORT, &GPIO_InitStructure);	

	LCD_DC_Data;			// DC引脚拉高，默认处于写数据状态
	LCD_Backlight_OFF;  	// 先关闭背光，初始化完成之后再打开
#endif
	LCD_CS_H;				// 拉高片选，禁止通信
}

/*****************************************************************************************
*	函 数 名: LCD_SPI_Config
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 初始化LCD的用到的SPI口
*	说    明: 无
******************************************************************************************/

void LCD_SPI_Config(void)
{		
	SPI_InitTypeDef  SPI_InitStructure;	

	LCD_SPI_APBClock_Enable;	// 使能外设时钟

	SPI_InitStructure.SPI_Direction 				= SPI_Direction_1Line_Tx;	// 单线只发模式
	SPI_InitStructure.SPI_Mode		 				= SPI_Mode_Master;			// 主机
	SPI_InitStructure.SPI_DataSize	 			= SPI_DataSize_8b;			// 8位数据宽度
	SPI_InitStructure.SPI_CPOL 					= SPI_CPOL_Low;				// SCLK时钟 空闲为低电平
	SPI_InitStructure.SPI_CPHA 					= SPI_CPHA_1Edge;				// 奇数跳变沿有效
	SPI_InitStructure.SPI_NSS						= SPI_NSS_Soft;				// 软件控制片选信号

// SPI3 挂载在APB1总线，总线时钟42MHz	
// 设置为2分频，得到21MHz的SPI驱动时钟
	SPI_InitStructure.SPI_BaudRatePrescaler 	= SPI_BaudRatePrescaler_4;	// 4分频=10.5MHz（杜邦线更稳；跑通后可改回 2 分频 21MHz）
	
	SPI_InitStructure.SPI_FirstBit 				= SPI_FirstBit_MSB;			// 先发送高位
	SPI_InitStructure.SPI_CRCPolynomial 		= 7;								// CRC校验项，这里用不到
	
	SPI_Init(LCD_SPI , &SPI_InitStructure);		// 进行初始化

	SPI_Cmd(LCD_SPI , ENABLE);		// 使能SPI
}

#if LCD_SPI_3WIRE
/*****************************************************************************************
*  3 线 9 位 SPI 底层发送（核心板“插线 SPI-LCD”：CLK=PB3, DIO=PB5, CS=PA15，无 DC 引脚）
*
*  每个字节在数据线上是 9 位：[D/C][b7..b0]，D/C=0 表示命令、D/C=1 表示数据。
*  STM32F4 的 SPI 只有 8/16 位帧，这里用 8 位 SPI 连续发 2 个字节凑 16 个时钟：
*      第 1 个字节 = (D/C << 7) | (data >> 1)
*      第 2 个字节 = data << 7
*  前 9 个时钟正好是完整的 9 位帧，后面 7 个时钟是多余的；发完后立刻拉高 CS，
*  让 ST7789 丢掉这 7 位（和 4 线模式“每字节拉高一次 CS”的做法一致）。
*  本函数就是“单字节模式”，命令、参数、零散数据都用它。
*****************************************************************************************/

static void LCD_3Wire_SendByte(uint8_t dc, uint8_t data)
{
	while((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);		// 等待发送缓冲区空
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);	// 等待上一帧彻底发完

	LCD_CS_L;
	LCD_SPI->DR = (uint8_t)(((dc & 1U) << 7) | (data >> 1));
	while((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
	LCD_SPI->DR = (uint8_t)(data << 7);
	while((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
	LCD_CS_H;
}

/* 把 8 个“有效数据字节”（每个都带 D/C=1）拼成 9 个线上字节：8 x 9bit = 72bit = 9byte。
   连续发 9 个字节且 CS 全程拉低，批量刷像素时比单字节模式快将近一倍。 */
static void LCD_3Wire_PackData8(const uint8_t *d, uint8_t *o)
{
	o[0] = (uint8_t)(0x80U | (d[0] >> 1));
	o[1] = (uint8_t)((d[0] << 7) | 0x40U | (d[1] >> 2));
	o[2] = (uint8_t)((d[1] << 6) | 0x20U | (d[2] >> 3));
	o[3] = (uint8_t)((d[2] << 5) | 0x10U | (d[3] >> 4));
	o[4] = (uint8_t)((d[3] << 4) | 0x08U | (d[4] >> 5));
	o[5] = (uint8_t)((d[4] << 3) | 0x04U | (d[5] >> 6));
	o[6] = (uint8_t)((d[5] << 2) | 0x02U | (d[6] >> 7));
	o[7] = (uint8_t)((d[6] << 1) | 0x01U);
	o[8] = d[7];
}

/* 用同一种颜色连续填 count 个像素（RGB565，高字节在前） */
static void LCD_3Wire_FillColor(uint16_t color, uint32_t count)
{
	uint8_t d[8], o[9];
	uint32_t groups = count >> 2;		// 4 个像素 = 8 个数据字节 = 9 个线上字节
	uint8_t hi = (uint8_t)(color >> 8);
	uint8_t lo = (uint8_t)color;
	uint8_t i;

	d[0] = hi; d[1] = lo; d[2] = hi; d[3] = lo;
	d[4] = hi; d[5] = lo; d[6] = hi; d[7] = lo;

	if (groups > 0U)
	{
		LCD_CS_L;
		while (groups-- > 0U)
		{
			LCD_3Wire_PackData8(d, o);
			for (i = 0U; i < 9U; i++)
			{
				while((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
				LCD_SPI->DR = o[i];
			}
		}
		while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
		LCD_CS_H;
	}

	count &= 3U;						// 不足 4 个像素的尾巴用单字节模式补
	while (count-- > 0U)
	{
		LCD_3Wire_SendByte(1U, hi);
		LCD_3Wire_SendByte(1U, lo);
	}
}
#endif


/*****************************************************************************************
*	函 数 名: LCD_WriteCommand
*	入口参数: CMD - 需要写入的控制指令
*	返 回 值: 无
*	函数功能: 用于写入控制字
*	说    明: 无
******************************************************************************************/

void  LCD_WriteCommand(uint8_t lcd_command)
{
#if LCD_SPI_3WIRE
	/* 3 线 9 位：D/C=0 表示命令，紧跟 8 位命令字 */
	LCD_3Wire_SendByte(0U, lcd_command);
#else
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); 	// 先判断SPI是否空闲，等待通信完成
	
	LCD_DC_Command;	//	DC引脚输出低，代表写指令	

	LCD_SPI->DR = lcd_command;		// 发送数据
	while( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);		// 等待发送缓冲区清空
	while( (LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);	//	等待通信完成

	LCD_DC_Data;	//	DC引脚输出高，代表写数据		
#endif
}

/****************************************************************************************************************************************
*	函 数 名: LCD_WriteData_8bit
*
*	入口参数: lcd_data - 需要写入的数据，8位
*
*	函数功能: 写入8位数据
*	
****************************************************************************************************************************************/

void  LCD_WriteData_8bit(uint8_t lcd_data)
{
#if LCD_SPI_3WIRE
	/* 3 线 9 位：D/C=1 表示数据 */
	LCD_3Wire_SendByte(1U, lcd_data);
#else
	LCD_SPI->DR = lcd_data;									// 发送数据
	while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	// 等待发送缓冲区清空
#endif
}

/****************************************************************************************************************************************
*	函 数 名: LCD_WriteData_16bitbit
*
*	入口参数: lcd_data - 需要写入的数据，16位
*
*	函数功能: 写入16位数据
*	
****************************************************************************************************************************************/

void  LCD_WriteData_16bit(uint16_t lcd_data)
{
#if LCD_SPI_3WIRE
	LCD_3Wire_SendByte(1U, (uint8_t)(lcd_data >> 8));
	LCD_3Wire_SendByte(1U, (uint8_t)lcd_data);
#else
	LCD_SPI->DR = lcd_data>>8;								// 发送数据，高8位
	while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	// 等待发送缓冲区清空	
	LCD_SPI->DR = lcd_data;									// 发送数据，低8位
	while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	// 等待发送缓冲区清空	
#endif
}


/****************************************************************************************************************************************
*	函 数 名: LCD_WriteBuff
*
*	入口参数: DataBuff - 数据区，DataSize - 数据长度
*
*	函数功能: 批量写入数据到屏幕
*	
****************************************************************************************************************************************/

void  LCD_WriteBuff(uint16_t *DataBuff, uint16_t DataSize)
{
#if LCD_SPI_3WIRE
	uint32_t i;
	uint8_t d[8], o[9];
	uint8_t k = 0U;
	uint8_t j;

	if (DataBuff == 0 || DataSize == 0U) return;

	LCD_CS_L;
	for (i = 0U; i < DataSize; i++)
	{
		d[k++] = (uint8_t)(DataBuff[i] >> 8);	// ST7789 先收像素高字节
		d[k++] = (uint8_t)DataBuff[i];
		if (k == 8U)							// 攒够 4 个像素（8 字节）打包成 9 字节发送
		{
			LCD_3Wire_PackData8(d, o);
			for (j = 0U; j < 9U; j++)
			{
				while((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
				LCD_SPI->DR = o[j];
			}
			k = 0U;
		}
	}
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
	LCD_CS_H;
	if (k > 0U)									// 不足 4 个像素的尾巴用单字节模式补发
	{
		for (j = 0U; j < k; j++) LCD_3Wire_SendByte(1U, d[j]);
	}
#else
	uint32_t i;

   LCD_SPI->CR1 &= 0xFFBF;					// 关闭SPI
   LCD_SPI->CR1 |= SPI_DataSize_16b;	// 切换成16位数据格式
   LCD_SPI->CR1 |= 0x0040;					// 使能SPI
	
	LCD_CS_L;	// 片选拉低，使能IC
	
	for(i=0;i<DataSize;i++)				
	{

		LCD_SPI->DR = DataBuff[i];
		while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	

	}
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高	
	
	LCD_SPI->CR1 &= 0xFFBF;	// 关闭SPI
   LCD_SPI->CR1 &= 0xF7FF;	// 切换成8位数据格式
   LCD_SPI->CR1 |= 0x0040;	// 使能SPI	
	
#endif
}

/*****************************************************************************************
*	函 数 名: LCD_Init
*	入口参数: 无
*	返 回 值: 无
*	函数功能: 初始化LCD屏幕
*	说    明: 		 
******************************************************************************************/

void SPI_LCD_Init(void)
{         
 	LCD_GPIO_Config();	// 初始化IO口
	LCD_SPI_Config();		// 初始化SPI配置
	
	/* 8 针屏 RES 直接接 3.3V（没有接 MCU 引脚）：先等电源稳定，再发一次 SWRESET 软件复位 */
	LCD_Delay(50);
	LCD_CS_L;					// 4 线模式下命令/数据不会自己拉 CS，先选中
	LCD_WriteCommand(0x01);		// SWRESET 软件复位
	LCD_Delay(150);				// 等待复位完成（ST7789 要求 120ms 以上）
	LCD_CS_H;
	LCD_CS_L;	// 片选拉低，使能IC，开始通信

 	LCD_WriteCommand(0x36);       // 显存访问控制 指令，用于设置访问显存的方式
	LCD_WriteData_8bit(0x00);     // 配置成 从上到下、从左到右，RGB像素格式

	LCD_WriteCommand(0x3A);			// 接口像素格式 指令，用于设置使用 12位、16位还是18位色
	LCD_WriteData_8bit(0x05);     // 此处配置成 16位 像素格式

// 接下来很多都是电压设置指令，直接使用厂家给设定值
 	LCD_WriteCommand(0xB2);			
	LCD_WriteData_8bit(0x0C);
	LCD_WriteData_8bit(0x0C); 
	LCD_WriteData_8bit(0x00); 
	LCD_WriteData_8bit(0x33); 
	LCD_WriteData_8bit(0x33); 			

	LCD_WriteCommand(0xB7);		   // 栅极电压设置指令	
	LCD_WriteData_8bit(0x35);     // VGH = 13.26V，VGL = -10.43V

	LCD_WriteCommand(0xBB);			// 公共电压设置指令
	LCD_WriteData_8bit(0x19);     // VCOM = 1.35V

	LCD_WriteCommand(0xC0);
	LCD_WriteData_8bit(0x2C);

	LCD_WriteCommand(0xC2);       // VDV 和 VRH 来源设置
	LCD_WriteData_8bit(0x01);     // VDV 和 VRH 由用户自由配置

	LCD_WriteCommand(0xC3);			// VRH电压 设置指令  
	LCD_WriteData_8bit(0x12);     // VRH电压 = 4.6+( vcom+vcom offset+vdv)
				
	LCD_WriteCommand(0xC4);		   // VDV电压 设置指令	
	LCD_WriteData_8bit(0x20);     // VDV电压 = 0v

	LCD_WriteCommand(0xC6); 		// 正常模式的帧率控制指令
	LCD_WriteData_8bit(0x0F);   	// 设置屏幕控制器的刷新帧率为60帧    

	LCD_WriteCommand(0xD0);			// 电源控制指令
	LCD_WriteData_8bit(0xA4);     // 无效数据，固定写入0xA4
	LCD_WriteData_8bit(0xA1);     // AVDD = 6.8V ，AVDD = -4.8V ，VDS = 2.3V

	LCD_WriteCommand(0xE0);       // 正极电压伽马值设定
	LCD_WriteData_8bit(0xD0);
	LCD_WriteData_8bit(0x04);
	LCD_WriteData_8bit(0x0D);
	LCD_WriteData_8bit(0x11);
	LCD_WriteData_8bit(0x13);
	LCD_WriteData_8bit(0x2B);
	LCD_WriteData_8bit(0x3F);
	LCD_WriteData_8bit(0x54);
	LCD_WriteData_8bit(0x4C);
	LCD_WriteData_8bit(0x18);
	LCD_WriteData_8bit(0x0D);
	LCD_WriteData_8bit(0x0B);
	LCD_WriteData_8bit(0x1F);
	LCD_WriteData_8bit(0x23);

	LCD_WriteCommand(0xE1);      // 负极电压伽马值设定
	LCD_WriteData_8bit(0xD0);
	LCD_WriteData_8bit(0x04);
	LCD_WriteData_8bit(0x0C);
	LCD_WriteData_8bit(0x11);
	LCD_WriteData_8bit(0x13);
	LCD_WriteData_8bit(0x2C);
	LCD_WriteData_8bit(0x3F);
	LCD_WriteData_8bit(0x44);
	LCD_WriteData_8bit(0x51);
	LCD_WriteData_8bit(0x2F);
	LCD_WriteData_8bit(0x1F);
	LCD_WriteData_8bit(0x1F);
	LCD_WriteData_8bit(0x20);
	LCD_WriteData_8bit(0x23);

	LCD_WriteCommand(0x21);       // 打开反显，因为面板是常黑型，操作需要反过来

 // 退出休眠指令，LCD控制器在刚上电、复位时，会自动进入休眠模式 ，因此操作屏幕之前，需要退出休眠  
	LCD_WriteCommand(0x11);       // 退出休眠 指令
	LCD_Delay(120);					// 需要等待120ms，让电源电压和时钟电路稳定下来
	
 // 打开显示指令，LCD控制器在刚上电、复位时，会自动关闭显示 
	LCD_WriteCommand(0x29);       // 打开显示  	

	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高		

// 以下进行一些驱动的默认设置
   LCD_SetDirection(Direction_V);  	      //	设置显示方向
	LCD_SetBackColor(LCD_BLACK);           // 设置背景色
 	LCD_SetColor(LCD_WHITE);               // 设置画笔色  
	LCD_Clear();                           // 清屏

   LCD_SetAsciiFont(&ASCII_Font16);       // 设置默认字体
   LCD_ShowNumMode(Fill_Zero);	      	// 设置变量显示模式，多余位填充空格还是填充0

// 全部设置完毕之后，打开背光	
#if !LCD_SPI_3WIRE
   LCD_Backlight_ON;  // 引脚输出高电平点亮背光
#endif
}

/****************************************************************************************************************************************
*	函 数 名:	 LCD_SetAddress
*
*	入口参数:	 x1 - 起始水平坐标   y1 - 起始垂直坐标  
*              x2 - 终点水平坐标   y2 - 终点垂直坐标	   
*	
*	函数功能:   设置需要显示的坐标区域		 			 
*****************************************************************************************************************************************/

void LCD_SetAddress(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2)		
{
	
	LCD_CS_L;	// 片选拉低，使能IC
	
	LCD_WriteCommand(0x2a);			//	列地址设置，即X坐标
	LCD_WriteData_16bit(x1+LCD.X_Offset);
	LCD_WriteData_16bit(x2+LCD.X_Offset);

	LCD_WriteCommand(0x2b);			//	行地址设置，即Y坐标
	LCD_WriteData_16bit(y1+LCD.Y_Offset);
	LCD_WriteData_16bit(y2+LCD.Y_Offset);

	LCD_WriteCommand(0x2c);			//	开始写入显存，即要显示的颜色数据
	
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高		
	
}


/****************************************************************************************************************************************
*	函 数 名:	LCD_SetColor
*
*	入口参数:	Color - 要显示的颜色，示例：0x0000FF 表示蓝色
*
*	函数功能:	此函数用于设置画笔的颜色，例如显示字符、画点画线、绘图的颜色
*
*	说    明:	1. 为了方便用户使用自定义颜色，入口参数 Color 使用24位 RGB888的颜色格式，用户无需关心颜色格式的转换
*					2. 24位的颜色中，从高位到低位分别对应 R、G、B  3个颜色通道
*
*****************************************************************************************************************************************/

void LCD_SetColor(uint32_t Color)
{
	uint16_t Red_Value = 0, Green_Value = 0, Blue_Value = 0; //各个颜色通道的值

	Red_Value   = (uint16_t)((Color&0x00F80000)>>8);   // 转换成 16位 的RGB565颜色
	Green_Value = (uint16_t)((Color&0x0000FC00)>>5);
	Blue_Value  = (uint16_t)((Color&0x000000F8)>>3);

	LCD.Color = (uint16_t)(Red_Value | Green_Value | Blue_Value);  // 将颜色写入全局LCD参数		
}

/****************************************************************************************************************************************
*	函 数 名:	LCD_SetBackColor
*
*	入口参数:	Color - 要显示的颜色，示例：0x0000FF 表示蓝色
*
*	函数功能:	设置背景色,此函数用于清屏以及显示字符的背景色
*
*	说    明:	1. 为了方便用户使用自定义颜色，入口参数 Color 使用24位 RGB888的颜色格式，用户无需关心颜色格式的转换
*					2. 24位的颜色中，从高位到低位分别对应 R、G、B  3个颜色通道
*
*****************************************************************************************************************************************/

void LCD_SetBackColor(uint32_t Color)
{
	uint16_t Red_Value = 0, Green_Value = 0, Blue_Value = 0; //各个颜色通道的值

	Red_Value   = (uint16_t)((Color&0x00F80000)>>8);   // 转换成 16位 的RGB565颜色
	Green_Value = (uint16_t)((Color&0x0000FC00)>>5);
	Blue_Value  = (uint16_t)((Color&0x000000F8)>>3);

	LCD.BackColor = (uint16_t)(Red_Value | Green_Value | Blue_Value);	// 将颜色写入全局LCD参数			   	
}



/****************************************************************************************************************************************
*	函 数 名:	LCD_SetDirection
*
*	入口参数:	direction - 要显示的方向
*
*	函数功能:	设置要显示的方向
*
*	说    明:   1. 可输入参数 Direction_H 、Direction_V 、Direction_H_Flip 、Direction_V_Flip        
*              2. 使用示例 LCD_DisplayDirection(Direction_H) ，即设置屏幕横屏显示
*
*****************************************************************************************************************************************/

void LCD_SetDirection(uint8_t direction)
{
	LCD.Direction = direction;    // 写入全局LCD参数

	LCD_CS_L;	// 片选拉低，使能IC
		
   if( direction == Direction_H )   // 横屏显示
   {
      LCD_WriteCommand(0x36);    		// 显存访问控制 指令，用于设置访问显存的方式
      LCD_WriteData_8bit(0x70);        // 横屏显示
      LCD.X_Offset   = 0;             // 设置控制器坐标偏移量
      LCD.Y_Offset   = 0;   
      LCD.Width      = LCD_Height;		// 重新赋值长、宽
      LCD.Height     = LCD_Width;		
   }
   else if( direction == Direction_V )
   {
      LCD_WriteCommand(0x36);    		// 显存访问控制 指令，用于设置访问显存的方式
      LCD_WriteData_8bit(0x00);        // 垂直显示
      LCD.X_Offset   = 0;              // 设置控制器坐标偏移量
      LCD.Y_Offset   = 0;     
      LCD.Width      = LCD_Width;		// 重新赋值长、宽
      LCD.Height     = LCD_Height;						
   }
   else if( direction == Direction_H_Flip )
   {
      LCD_WriteCommand(0x36);   			 // 显存访问控制 指令，用于设置访问显存的方式
      LCD_WriteData_8bit(0xA0);         // 横屏显示，并上下翻转，RGB像素格式
      LCD.X_Offset   = 80;              // 设置控制器坐标偏移量
      LCD.Y_Offset   = 0;      
      LCD.Width      = LCD_Height;		 // 重新赋值长、宽
      LCD.Height     = LCD_Width;				
   }
   else if( direction == Direction_V_Flip )
   {
      LCD_WriteCommand(0x36);    		// 显存访问控制 指令，用于设置访问显存的方式
      LCD_WriteData_8bit(0xC0);        // 垂直显示 ，并上下翻转，RGB像素格式
      LCD.X_Offset   = 0;              // 设置控制器坐标偏移量
      LCD.Y_Offset   = 80;     
      LCD.Width      = LCD_Width;		// 重新赋值长、宽
      LCD.Height     = LCD_Height;				
   }     
   
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高			
}


/****************************************************************************************************************************************
*	函 数 名:	LCD_SetAsciiFont
*
*	入口参数:	*fonts - 要设置的ASCII字体
*
*	函数功能:	设置ASCII字体，可选择使用 3216/2412/2010/1608/1206 五种大小的字体
*
*	说    明:	1. 使用示例 LCD_SetAsciiFont(&ASCII_Font16) ，即设置 2412的 ASCII字体
*					2. 相关字模存放在 lcd_fonts.c 			
*
*****************************************************************************************************************************************/

void LCD_SetAsciiFont(pFONT *Asciifonts)
{
  LCD_AsciiFonts = Asciifonts;
}

/****************************************************************************************************************************************
*	函 数 名:	LCD_Clear
*
*	函数功能:	清屏函数，将LCD清除为 LCD.BackColor 的颜色
*
*	说    明:	先用 LCD_SetBackColor() 设置要清除的背景色，再调用该函数清屏即可
*
*****************************************************************************************************************************************/

void LCD_Clear(void)
{
#if LCD_SPI_3WIRE
	LCD_SetAddress(0,0,LCD.Width-1,LCD.Height-1);			//设置坐标	
	LCD_3Wire_FillColor((uint16_t)LCD.BackColor, (uint32_t)LCD.Width * LCD.Height);
#else
	uint32_t i;

	LCD_SetAddress(0,0,LCD.Width-1,LCD.Height-1);			//设置坐标	

   LCD_SPI->CR1 &= 0xFFBF;					// 关闭SPI
   LCD_SPI->CR1 |= SPI_DataSize_16b;	// 切换成16位数据格式
   LCD_SPI->CR1 |= 0x0040;					// 使能SPI
	
	LCD_CS_L;	// 片选拉低，使能IC
	
	for(i=0;i<LCD.Width*LCD.Height;i++)				
	{

		LCD_SPI->DR = LCD.BackColor;
		while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	

	}
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高	
	
	LCD_SPI->CR1 &= 0xFFBF;	// 关闭SPI
   LCD_SPI->CR1 &= 0xF7FF;	// 切换成8位数据格式
   LCD_SPI->CR1 |= 0x0040;	// 使能SPI
#endif
}


/****************************************************************************************************************************************
*	函 数 名:	LCD_ClearRect
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					width  - 要清除区域的横向长度
*					height - 要清除区域的纵向宽度
*
*	函数功能:	局部清屏函数，将指定位置对应的区域清除为 LCD.BackColor 的颜色
*
*	说    明:	1. 先用 LCD_SetBackColor() 设置要清除的背景色，再调用该函数清屏即可
*				   2. 使用示例 LCD_ClearRect( 10, 10, 100, 50) ，清除坐标(10,10)开始的长100宽50的区域
*
*****************************************************************************************************************************************/

void LCD_ClearRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
#if LCD_SPI_3WIRE
	LCD_SetAddress( x, y, x+width-1, y+height-1);	// 设置坐标	
	LCD_3Wire_FillColor((uint16_t)LCD.BackColor, (uint32_t)width * height);
#else
	uint16_t i;

   LCD_SetAddress( x, y, x+width-1, y+height-1);	// 设置坐标	

   LCD_SPI->CR1 &= 0xFFBF;					// 关闭SPI
   LCD_SPI->CR1 |= SPI_DataSize_16b;	// 切换成16位数据格式
   LCD_SPI->CR1 |= 0x0040;					// 使能SPI
	
	LCD_CS_L;	// 片选拉低，使能IC
	
	for(i=0;i<width*height;i++)				
	{

		LCD_SPI->DR = LCD.BackColor;
		while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	

	}
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高	
	
	LCD_SPI->CR1 &= 0xFFBF;	// 关闭SPI
   LCD_SPI->CR1 &= 0xF7FF;	// 切换成8位数据格式
   LCD_SPI->CR1 |= 0x0040;	// 使能SPI
#endif
}


/****************************************************************************************************************************************
*	函 数 名:	LCD_DrawPoint
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					color  - 要绘制的颜色，使用 24位 RGB888 的颜色格式，用户无需关心颜色格式的转换
*
*	函数功能:	在指定坐标绘制指定颜色的点
*
*	说    明:	使用示例 LCD_DrawPoint( 10, 10, 0x0000FF) ，在坐标(10,10)绘制蓝色的点
*
*****************************************************************************************************************************************/

void LCD_DrawPoint(uint16_t x,uint16_t y,uint32_t color)
{
	LCD_SetAddress(x,y,x,y);	//	设置坐标 
	
	LCD_CS_L;	// 片选拉低，使能IC

	LCD_WriteData_16bit(LCD.Color)	;
	
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高		
} 


/****************************************************************************************************************************************
*	函 数 名:	LCD_DisplayChar
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					c  - ASCII字符
*
*	函数功能:	在指定坐标显示指定的字符
*
*	说    明:	1. 可设置要显示的字体，例如使用 LCD_SetAsciiFont(&ASCII_Font16) 设置为 2412的ASCII字体
*					2.	可设置要显示的颜色，例如使用 LCD_SetColor(0xff0000FF) 设置为蓝色
*					3. 可设置对应的背景色，例如使用 LCD_SetBackColor(0x000000) 设置为黑色的背景色
*					4. 使用示例 LCD_DisplayChar( 10, 10, 'a') ，在坐标(10,10)显示字符 'a'
*
*****************************************************************************************************************************************/

void LCD_DisplayChar(uint16_t x, uint16_t y,uint8_t c)
{
	uint16_t  index = 0, counter = 0 ,i = 0, w = 0;		// 计数变量
   uint8_t   disChar;		//存储字符的地址

	if (c >= 'a' && c <= 'z') c -= 32;
    if (c < 32 || c > 95) c = '?';
    c = c - 32; 	// 计算ASCII字符的偏移
	
	LCD_CS_L;	// 片选拉低，使能IC


	for(index = 0; index < LCD_AsciiFonts->Sizes; index++)	
	{
		disChar = LCD_AsciiFonts->pTable[c*LCD_AsciiFonts->Sizes + index]; //获取字符的模值
		for(counter = 0; counter < 8; counter++)
		{ 
			if(disChar & 0x01)	
			{		
            LCD_Buff[i] =  LCD.Color;			// 当前模值不为0时，使用画笔色绘点
			}
			else		
			{		
            LCD_Buff[i] = LCD.BackColor;		//否则使用背景色绘制点
			}
			disChar >>= 1;
			i++;
         w++;
 			if( w == LCD_AsciiFonts->Width ) // 如果写入的数据达到了字符宽度，则退出当前循环
			{								   // 进入下一字符的写入的绘制
				w = 0;
				break;
			}        
		}	
	}		
   LCD_SetAddress( x, y, x+LCD_AsciiFonts->Width-1, y+LCD_AsciiFonts->Height-1);	   // 设置坐标	
   LCD_WriteBuff(LCD_Buff,LCD_AsciiFonts->Width*LCD_AsciiFonts->Height);          // 写入显存
}

/****************************************************************************************************************************************
*	函 数 名:	LCD_DisplayString
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					p - ASCII字符串的首地址
*
*	函数功能:	在指定坐标显示指定的字符串
*
*	说    明:	1. 可设置要显示的字体，例如使用 LCD_SetAsciiFont(&ASCII_Font16) 设置为 2412的ASCII字体
*					2.	可设置要显示的颜色，例如使用 LCD_SetColor(0x0000FF) 设置为蓝色
*					3. 可设置对应的背景色，例如使用 LCD_SetBackColor(0x000000) 设置为黑色的背景色
*					4. 使用示例 LCD_DisplayString( 10, 10, "LXB") ，在起始坐标为(10,10)的地方显示字符串"LXB"
*
*****************************************************************************************************************************************/

void LCD_DisplayString( uint16_t x, uint16_t y, char *p) 
{  
	while ((x < LCD.Width) && (*p != 0))	//判断显示坐标是否超出显示区域并且字符是否为空字符
	{
		 LCD_DisplayChar( x,y,*p);
		 x += LCD_AsciiFonts->Width; //显示下一个字符
		 p++;	//取下一个字符地址
	}
}

/****************************************************************************************************************************************
*	函 数 名:	LCD_SetTextFont
*
*	入口参数:	*fonts - 要设置的文本字体
*
*	函数功能:	设置文本字体，包括中文和ASCII字符，
*
*	说    明:	1. 可选择使用 3232/2424/2020/1616/1212 五种大小的中文字体，
*						并且对应的设置ASCII字体为 3216/2412/2010/1608/1206
*					2. 相关字模存放在 lcd_fonts.c 
*					3. 中文字库使用的是小字库，即用到了对应的汉字再去取模
*					4. 使用示例 LCD_SetTextFont(&CH_Font24) ，即设置 2424的中文字体以及2412的ASCII字符字体
*
*****************************************************************************************************************************************/

void LCD_SetTextFont(pFONT *fonts)
{
	LCD_CHFonts = fonts;		// 设置中文字体
	switch(fonts->Width )
	{
		case 12:	LCD_AsciiFonts = &ASCII_Font12;	break;	// 设置ASCII字符的字体为 1206
		case 16:	LCD_AsciiFonts = &ASCII_Font16;	break;	// 设置ASCII字符的字体为 1608
		case 20:	LCD_AsciiFonts = &ASCII_Font20;	break;	// 设置ASCII字符的字体为 2010	
		case 24:	LCD_AsciiFonts = &ASCII_Font16;	break;	// 设置ASCII字符的字体为 2412
		case 32:	LCD_AsciiFonts = &ASCII_Font32;	break;	// 设置ASCII字符的字体为 3216		
		default: break;
	}
}
/******************************************************************************************************************************************
*	函 数 名:	LCD_DisplayChinese
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					pText - 中文字符
*
*	函数功能:	在指定坐标显示指定的单个中文字符
*
*	说    明:	1. 可设置要显示的字体，例如使用 LCD_SetTextFont(&CH_Font24) 设置为 2424的中文字体以及2412的ASCII字符字体
*					2.	可设置要显示的颜色，例如使用 LCD_SetColor(0xff0000FF) 设置为蓝色
*					3. 可设置对应的背景色，例如使用 LCD_SetBackColor(0xff000000) 设置为黑色的背景色
*					4. 使用示例 LCD_DisplayChinese( 10, 10, "反") ，在坐标(10,10)显示中文字符"反"
*
*****************************************************************************************************************************************/

void LCD_DisplayChinese(uint16_t x, uint16_t y, char *pText) 
{
	uint16_t  i=0,index = 0, counter = 0; uint8_t found=0;	// 计数变量
	uint16_t  addr=0;	// 字模地址
   uint8_t   disChar;	//字模的值
	uint16_t  Xaddress = 0; //水平坐标

	while(1)
	{		
		// 对比数组中的汉字编码，用以定位该汉字字模的地址		
		if ( *(LCD_CHFonts->pTable + (i+1)*LCD_CHFonts->Sizes + 0)==*pText && *(LCD_CHFonts->pTable + (i+1)*LCD_CHFonts->Sizes + 1)==*(pText+1) )	
		{   
			addr=i; found=1;	// 字模地址偏移
			break;
		}				
		i+=2;	// 每个中文字符编码占两字节

		if(i+2 > LCD_CHFonts->Table_Rows)	break;	// 字模列表中无相应的汉字	
	}	
	if(found==0)	return;	// 移植修正：未找到该汉字，直接返回
	i=0;
	for(index = 0; index <LCD_CHFonts->Sizes; index++)
	{	
		disChar = *(LCD_CHFonts->pTable + (addr)*LCD_CHFonts->Sizes + index);	// 获取相应的字模地址
		
		for(counter = 0; counter < 8; counter++)
		{ 
			if(disChar & 0x01)	
			{		
            LCD_Buff[i] =  LCD.Color;			// 当前模值不为0时，使用画笔色绘点
			}
			else		
			{		
            LCD_Buff[i] = LCD.BackColor;		// 否则使用背景色绘制点
			}
         i++;
			disChar >>= 1;
			Xaddress++;  //水平坐标自加
			
			if( Xaddress == LCD_CHFonts->Width ) 	//	如果水平坐标达到了字符宽度，则退出当前循环
			{														//	进入下一行的绘制
				Xaddress = 0;
				break;
			}
		}	
	}	
   LCD_SetAddress( x, y, x+LCD_CHFonts->Width-1, y+LCD_CHFonts->Height-1);	   // 设置坐标	
   LCD_WriteBuff(LCD_Buff,LCD_CHFonts->Width*LCD_CHFonts->Height);            // 写入显存
}

/*****************************************************************************************************************************************
*	函 数 名:	LCD_DisplayText
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					pText - 字符串，可以显示中文或者ASCII字符
*
*	函数功能:	在指定坐标显示指定的字符串
*
*	说    明:	1. 可设置要显示的字体，例如使用 LCD_SetTextFont(&CH_Font24) 设置为 2424的中文字体以及2412的ASCII字符字体
*					2.	可设置要显示的颜色，例如使用 LCD_SetColor(0xff0000FF) 设置为蓝色
*					3. 可设置对应的背景色，例如使用 LCD_SetBackColor(0xff000000) 设置为黑色的背景色
*					4. 使用示例 LCD_DisplayChinese( 10, 10, "中国海洋大学") ，在坐标(10,10)显示该字符串；字模需先在 lcd_fonts.c 里存在
*
**********************************************************************************************************************************LXB*******/

void LCD_DisplayText(uint16_t x, uint16_t y, char *pText) 
{  
 	
	while(*pText != 0)	// 判断是否为空字符
	{
		if(*pText<=0x7F)	// 判断是否为ASCII码
		{
			LCD_DisplayChar(x,y,*pText);	// 显示ASCII
			x+=LCD_AsciiFonts->Width;				// 水平坐标调到下一个字符处
			pText++;								// 字符串地址+1
		}
		else					// 若字符为汉字
		{			
			LCD_DisplayChinese(x,y,pText);	// 显示汉字
			x+=LCD_CHFonts->Width;				// 水平坐标调到下一个字符处
			pText+=2;								// 字符串地址+2，汉字的编码要2字节
		}
	}	
}

/*****************************************************************************************************************************************
*	函 数 名:	LCD_ShowNumMode
*
*	入口参数:	mode - 设置变量的显示模式
*
*	函数功能:	设置变量显示时多余位补0还是补空格，可输入参数 Fill_Space 填充空格，Fill_Zero 填充零
*
*	说    明:   1. 只有 LCD_DisplayNumber() 显示整数 和 LCD_DisplayDecimals()显示小数 这两个函数用到
*					2. 使用示例 LCD_ShowNumMode(Fill_Zero) 设置多余位填充0，例如 123 可以显示为 000123
*
*****************************************************************************************************************************************/

void LCD_ShowNumMode(uint8_t mode)
{
	LCD.ShowNum_Mode = mode;
}


/*****************************************************************************************************************************************
*	函 数 名:	LCD_DisplayNumber
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					number - 要显示的数字,范围在 -2147483648~2147483647 之间
*					len - 数字的位数，如果位数超过len，将按其实际长度输出，如果需要显示负数，请预留一个位的符号显示空间
*
*	函数功能:	在指定坐标显示指定的整数变量
*
*	说    明:	1. 可设置要显示的字体，例如使用 LCD_SetAsciiFont(&ASCII_Font16) 设置为的ASCII字符字体
*					2.	可设置要显示的颜色，例如使用 LCD_SetColor(0x0000FF) 设置为蓝色
*					3. 可设置对应的背景色，例如使用 LCD_SetBackColor(0x000000) 设置为黑色的背景色
*					4. 使用示例 LCD_DisplayNumber( 10, 10, a, 5) ，在坐标(10,10)显示指定变量a,总共5位，多余位补0或空格，
*						例如 a=123 时，会根据 LCD_ShowNumMode()的设置来显示  123(前面两个空格位) 或者00123
*						
*****************************************************************************************************************************************/

void  LCD_DisplayNumber( uint16_t x, uint16_t y, int32_t number, uint8_t len) 
{  
	char   Number_Buffer[15];				// 用于存储转换后的字符串

	if( LCD.ShowNum_Mode == Fill_Zero)	// 多余位补0
	{
		sprintf( Number_Buffer , "%0.*d",len, number );	// 将 number 转换成字符串，便于显示		
	}
	else			// 多余位补空格
	{	
		sprintf( Number_Buffer , "%*d",len, number );	// 将 number 转换成字符串，便于显示		
	}
	
	LCD_DisplayString( x, y,(char *)Number_Buffer) ;  // 将转换得到的字符串显示出来
	
}

/***************************************************************************************************************************************
*	函 数 名:	LCD_DisplayDecimals
*
*	入口参数:	x - 起始水平坐标
*					y - 起始垂直坐标
*					decimals - 要显示的数字, double型取值1.7 x 10^（-308）~ 1.7 x 10^（+308），但是能确保准确的有效位数为15~16位
*
*       			len - 整个变量的总位数（包括小数点和负号），若实际的总位数超过了指定的总位数，将按实际的总长度位输出，
*							示例1：小数 -123.123 ，指定 len <=8 的话，则实际照常输出 -123.123
*							示例2：小数 -123.123 ，指定 len =10 的话，则实际输出   -123.123(负号前面会有两个空格位) 
*							示例3：小数 -123.123 ，指定 len =10 的话，当调用函数 LCD_ShowNumMode() 设置为填充0模式时，实际输出 -00123.123 
*
*					decs - 要保留的小数位数，若小数的实际位数超过了指定的小数位，则按指定的宽度四舍五入输出
*							 示例：1.12345 ，指定 decs 为4位的话，则输出结果为1.1235
*
*	函数功能:	在指定坐标显示指定的变量，包括小数
*
*	说    明:	1. 可设置要显示的字体，例如使用 LCD_SetAsciiFont(&ASCII_Font16) 设置为的ASCII字符字体
*					2.	可设置要显示的颜色，例如使用 LCD_SetColor(0x0000FF) 设置为蓝色
*					3. 可设置对应的背景色，例如使用 LCD_SetBackColor(0x000000) 设置为黑色的背景色
*					4. 使用示例 LCD_DisplayDecimals( 10, 10, a, 5, 3) ，在坐标(10,10)显示字变量a,总长度为5位，其中保留3位小数
*						
*****************************************************************************************************************************************/

void  LCD_DisplayDecimals( uint16_t x, uint16_t y, double decimals, uint8_t len, uint8_t decs) 
{  
	char  Number_Buffer[20];				// 用于存储转换后的字符串
	
	if( LCD.ShowNum_Mode == Fill_Zero)	// 多余位填充0模式
	{
		sprintf( Number_Buffer , "%0*.*lf",len,decs, decimals );	// 将 number 转换成字符串，便于显示		
	}
	else		// 多余位填充空格
	{
		sprintf( Number_Buffer , "%*.*lf",len,decs, decimals );	// 将 number 转换成字符串，便于显示		
	}
	
	LCD_DisplayString( x, y,(char *)Number_Buffer) ;	// 将转换得到的字符串显示出来
}


/***************************************************************************************************************************************
*	函 数 名: LCD_DrawLine
*
*	入口参数: x1 - 起点 水平坐标
*			 	 y1 - 起点 垂直坐标
*
*				 x2 - 终点 水平坐标
*            y2 - 终点 垂直坐标
*
*	函数功能: 在两点之间画线
*
*	说    明: 该函数移植于ST官方评估板的例程
*						 
*****************************************************************************************************************************************/

#define ABS(X)  ((X) > 0 ? (X) : -(X))    

void LCD_DrawLine(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2)
{
	int16_t deltax = 0, deltay = 0, x = 0, y = 0, xinc1 = 0, xinc2 = 0, 
	yinc1 = 0, yinc2 = 0, den = 0, num = 0, numadd = 0, numpixels = 0, 
	curpixel = 0;

	deltax = ABS(x2 - x1);        /* The difference between the x's */
	deltay = ABS(y2 - y1);        /* The difference between the y's */
	x = x1;                       /* Start x off at the first pixel */
	y = y1;                       /* Start y off at the first pixel */

	if (x2 >= x1)                 /* The x-values are increasing */
	{
	 xinc1 = 1;
	 xinc2 = 1;
	}
	else                          /* The x-values are decreasing */
	{
	 xinc1 = -1;
	 xinc2 = -1;
	}

	if (y2 >= y1)                 /* The y-values are increasing */
	{
	 yinc1 = 1;
	 yinc2 = 1;
	}
	else                          /* The y-values are decreasing */
	{
	 yinc1 = -1;
	 yinc2 = -1;
	}

	if (deltax >= deltay)         /* There is at least one x-value for every y-value */
	{
	 xinc1 = 0;                  /* Don't change the x when numerator >= denominator */
	 yinc2 = 0;                  /* Don't change the y for every iteration */
	 den = deltax;
	 num = deltax / 2;
	 numadd = deltay;
	 numpixels = deltax;         /* There are more x-values than y-values */
	}
	else                          /* There is at least one y-value for every x-value */
	{
	 xinc2 = 0;                  /* Don't change the x for every iteration */
	 yinc1 = 0;                  /* Don't change the y when numerator >= denominator */
	 den = deltay;
	 num = deltay / 2;
	 numadd = deltax;
	 numpixels = deltay;         /* There are more y-values than x-values */
	}
	for (curpixel = 0; curpixel <= numpixels; curpixel++)
	{
	 LCD_DrawPoint(x,y,LCD.Color);             /* Draw the current pixel */
	 num += numadd;              /* Increase the numerator by the top of the fraction */
	 if (num >= den)             /* Check if numerator >= denominator */
	 {
		num -= den;               /* Calculate the new numerator value */
		x += xinc1;               /* Change the x as appropriate */
		y += yinc1;               /* Change the y as appropriate */
	 }
	 x += xinc2;                 /* Change the x as appropriate */
	 y += yinc2;                 /* Change the y as appropriate */
	}  
}


/***************************************************************************************************************************************
*	函 数 名: LCD_DrawLine_V
*
*	入口参数: x - 水平坐标
*			 	 y - 垂直坐标
*				 height - 垂直宽度
*
*	函数功能: 在指点位置绘制指定长宽的 垂直 线
*
*	说    明: 1. 该函数移植于ST官方评估板的例程
*				 2. 要绘制的区域不能超过屏幕的显示区域		
*            3. 如果只是画垂直的线，优先使用此函数，速度比 LCD_DrawLine 快很多
*  性能测试：
*****************************************************************************************************************************************/

void LCD_DrawLine_V(uint16_t x, uint16_t y, uint16_t height)
{
   uint16_t i ; // 计数变量

	for (i = 0; i < height; i++)
	{
       LCD_Buff[i] =  LCD.Color;  // 写入缓冲区
   }   
   LCD_SetAddress( x, y, x, y+height-1);	     // 设置坐标	

   LCD_WriteBuff(LCD_Buff,height);          // 写入显存
}

/***************************************************************************************************************************************
*	函 数 名: LCD_DrawLine_H
*
*	入口参数: x - 水平坐标
*			 	 y - 垂直坐标
*				 width  - 水平宽度
*
*	函数功能: 在指点位置绘制指定长宽的 水平 线
*
*	说    明: 1. 该函数移植于ST官方评估板的例程
*				 2. 要绘制的区域不能超过屏幕的显示区域		
*            3. 如果只是画 水平 的线，优先使用此函数，速度比 LCD_DrawLine 快很多
*  性能测试：
**********************************************************************************************************************************LXB*******/

void LCD_DrawLine_H(uint16_t x, uint16_t y, uint16_t width)
{
   uint16_t i ; // 计数变量

	for (i = 0; i < width; i++)
	{
       LCD_Buff[i] =  LCD.Color;  // 写入缓冲区
   }   
   LCD_SetAddress( x, y, x+width-1, y);	     // 设置坐标	

   LCD_WriteBuff(LCD_Buff,width);          // 写入显存
}

/***************************************************************************************************************************************
*	函 数 名: LCD_DrawRect
*
*	入口参数: x - 水平坐标
*			 	 y - 垂直坐标
*			 	 width  - 水平宽度
*				 height - 垂直宽度
*
*	函数功能: 在指点位置绘制指定长宽的矩形线条
*
*	说    明: 1. 该函数移植于ST官方评估板的例程
*				 2. 要绘制的区域不能超过屏幕的显示区域
*						 
*****************************************************************************************************************************************/

void LCD_DrawRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
   // 绘制水平线
   LCD_DrawLine_H( x,  y,  width);           
   LCD_DrawLine_H( x,  y+height-1,  width);

   // 绘制垂直线
   LCD_DrawLine_V( x,  y,  height);
   LCD_DrawLine_V( x+width-1,  y,  height);
}



/***************************************************************************************************************************************
*	函 数 名: LCD_DrawCircle
*
*	入口参数: x - 圆心 水平坐标
*			 	 y - 圆心 垂直坐标
*			 	 r  - 半径
*
*	函数功能: 在坐标 (x,y) 绘制半径为 r 的圆形线条
*
*	说    明: 1. 该函数移植于ST官方评估板的例程
*				 2. 要绘制的区域不能超过屏幕的显示区域
*
*****************************************************************************************************************************************/

void LCD_DrawCircle(uint16_t x, uint16_t y, uint16_t r)
{
	int Xadd = -r, Yadd = 0, err = 2-2*r, e2;
	do {   

		LCD_DrawPoint(x-Xadd,y+Yadd,LCD.Color);
		LCD_DrawPoint(x+Xadd,y+Yadd,LCD.Color);
		LCD_DrawPoint(x+Xadd,y-Yadd,LCD.Color);
		LCD_DrawPoint(x-Xadd,y-Yadd,LCD.Color);
		
		e2 = err;
		if (e2 <= Yadd) {
			err += ++Yadd*2+1;
			if (-Xadd == Yadd && e2 <= Xadd) e2 = 0;
		}
		if (e2 > Xadd) err += ++Xadd*2+1;
    }
    while (Xadd <= 0);   
}


/***************************************************************************************************************************************
*	函 数 名: LCD_DrawEllipse
*
*	入口参数: x - 圆心 水平坐标
*			 	 y - 圆心 垂直坐标
*			 	 r1  - 水平半轴的长度
*				 r2  - 垂直半轴的长度
*
*	函数功能: 在坐标 (x,y) 绘制水平半轴为 r1 垂直半轴为 r2 的椭圆线条
*
*	说    明: 1. 该函数移植于ST官方评估板的例程
*				 2. 要绘制的区域不能超过屏幕的显示区域
*
*****************************************************************************************************************************************/

void LCD_DrawEllipse(int x, int y, int r1, int r2)
{
  int Xadd = -r1, Yadd = 0, err = 2-2*r1, e2;
  float K = 0, rad1 = 0, rad2 = 0;
   
  rad1 = r1;
  rad2 = r2;
  
  if (r1 > r2)
  { 
    do {
      K = (float)(rad1/rad2);
		 
		LCD_DrawPoint(x-Xadd,y+(uint16_t)(Yadd/K),LCD.Color);
		LCD_DrawPoint(x+Xadd,y+(uint16_t)(Yadd/K),LCD.Color);
		LCD_DrawPoint(x+Xadd,y-(uint16_t)(Yadd/K),LCD.Color);
		LCD_DrawPoint(x-Xadd,y-(uint16_t)(Yadd/K),LCD.Color);     
		 
      e2 = err;
      if (e2 <= Yadd) {
        err += ++Yadd*2+1;
        if (-Xadd == Yadd && e2 <= Xadd) e2 = 0;
      }
      if (e2 > Xadd) err += ++Xadd*2+1;
    }
    while (Xadd <= 0);
  }
  else
  {
    Yadd = -r2; 
    Xadd = 0;
    do { 
      K = (float)(rad2/rad1);

		LCD_DrawPoint(x-(uint16_t)(Xadd/K),y+Yadd,LCD.Color);
		LCD_DrawPoint(x+(uint16_t)(Xadd/K),y+Yadd,LCD.Color);
		LCD_DrawPoint(x+(uint16_t)(Xadd/K),y-Yadd,LCD.Color);
		LCD_DrawPoint(x-(uint16_t)(Xadd/K),y-Yadd,LCD.Color);  
		 
      e2 = err;
      if (e2 <= Xadd) {
        err += ++Xadd*3+1;
        if (-Yadd == Xadd && e2 <= Yadd) e2 = 0;
      }
      if (e2 > Yadd) err += ++Yadd*3+1;     
    }
    while (Yadd <= 0);
  }
}


/***************************************************************************************************************************************
*	函 数 名: LCD_FillCircle
*
*	入口参数: x - 圆心 水平坐标
*			 	 y - 圆心 垂直坐标
*			 	 r  - 半径
*
*	函数功能: 在坐标 (x,y) 填充半径为 r 的圆形区域
*
*	说    明: 1. 该函数移植于ST官方评估板的例程
*				 2. 要绘制的区域不能超过屏幕的显示区域
*
*****************************************************************************************************************************************/

void LCD_FillCircle(uint16_t x, uint16_t y, uint16_t r)
{
  int32_t  D;    /* Decision Variable */ 
  uint32_t  CurX;/* Current X Value */
  uint32_t  CurY;/* Current Y Value */ 
  
  D = 3 - (r << 1);
  
  CurX = 0;
  CurY = r;
  
  while (CurX <= CurY)
  {
    if(CurY > 0) 
    { 
      LCD_DrawLine_V(x - CurX, y - CurY,2*CurY);
      LCD_DrawLine_V(x + CurX, y - CurY,2*CurY);
    }
    
    if(CurX > 0) 
    {
		// LCD_DrawLine(x - CurY, y - CurX,x - CurY,y - CurX + 2*CurX);
		// LCD_DrawLine(x + CurY, y - CurX,x + CurY,y - CurX + 2*CurX); 	

      LCD_DrawLine_V(x - CurY, y - CurX,2*CurX);
      LCD_DrawLine_V(x + CurY, y - CurX,2*CurX);
    }
    if (D < 0)
    { 
      D += (CurX << 2) + 6;
    }
    else
    {
      D += ((CurX - CurY) << 2) + 10;
      CurY--;
    }
    CurX++;
  }
  LCD_DrawCircle(x, y, r);  
}

/***************************************************************************************************************************************
*	函 数 名: LCD_FillRect
*
*	入口参数: x - 水平坐标
*			 	 y - 垂直坐标
*			 	 width  - 水平宽度
*				 height -垂直宽度
*
*	函数功能: 在坐标 (x,y) 填充指定长宽的实心矩形
*
*	说    明: 要绘制的区域不能超过屏幕的显示区域
*						 
*****************************************************************************************************************************************/

void LCD_FillRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
#if LCD_SPI_3WIRE
	LCD_SetAddress( x, y, x+width-1, y+height-1);	// 设置坐标	
	LCD_3Wire_FillColor((uint16_t)LCD.Color, (uint32_t)width * height);
#else
	uint16_t i;

   LCD_SetAddress( x, y, x+width-1, y+height-1);	// 设置坐标	

   LCD_SPI->CR1 &= 0xFFBF;					// 关闭SPI
   LCD_SPI->CR1 |= SPI_DataSize_16b;	// 切换成16位数据格式
   LCD_SPI->CR1 |= 0x0040;					// 使能SPI
	
	LCD_CS_L;	// 片选拉低，使能IC
	
	for(i=0;i<width*height;i++)				
	{

		LCD_SPI->DR = LCD.Color;
		while ( (LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);	

	}
	while((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET); //	等待通信完成
	LCD_CS_H;	// 片选拉高	
	
	LCD_SPI->CR1 &= 0xFFBF;	// 关闭SPI
   LCD_SPI->CR1 &= 0xF7FF;	// 切换成8位数据格式
   LCD_SPI->CR1 |= 0x0040;	// 使能SPI
#endif
}


/***************************************************************************************************************************************
*	函 数 名: LCD_DrawImage
*
*	入口参数: x - 起始水平坐标
*				 y - 起始垂直坐标
*			 	 width  - 图片的水平宽度
*				 height - 图片的垂直宽度
*				*pImage - 图片数据存储区的首地址
*
*	函数功能: 在指定坐标处显示图片
*
*	说    明: 1.要显示的图片需要事先进行取模、获悉图片的长度和宽度
*            2.使用 LCD_SetColor() 函数设置画笔色，LCD_SetBackColor() 设置背景色
*						 
*****************************************************************************************************************************************/

void 	LCD_DrawImage(uint16_t x,uint16_t y,uint16_t width,uint16_t height,const uint8_t *pImage) 
{  
   uint8_t   disChar;	         // 字模的值
	uint16_t  Xaddress = x;       // 水平坐标
 	uint16_t  Yaddress = y;       // 垂直坐标  
	uint16_t  i=0,j=0,m=0;        // 计数变量
	uint16_t  BuffCount = 0;      // 缓冲区计数
   uint16_t  Buff_Height = 0;    // 缓冲区的行数

// 因为缓冲区大小有限，需要分多次写入
   if(width==0 || height==0)  return;              // 移植修正：避免除0
   Buff_Height = (sizeof(LCD_Buff)/sizeof(LCD_Buff[0])) / width;    // 计算缓冲区能够写入图片的多少行（移植修正：按宽度计算，防止缓冲区溢出）

	for(i = 0; i <height; i++)             // 循环按行写入
	{
		for(j = 0; j <(float)width/8; j++)  
		{
			disChar = *pImage;

			for(m = 0; m < 8; m++)
			{ 
				if(disChar & 0x01)	
				{		
               LCD_Buff[BuffCount] =  LCD.Color;			// 当前模值不为0时，使用画笔色绘点
				}
				else		
				{		
				   LCD_Buff[BuffCount] = LCD.BackColor;		//否则使用背景色绘制点
				}
				disChar >>= 1;     // 模值移位
				Xaddress++;        // 水平坐标自加
				BuffCount++;       // 缓冲区计数       
				if( (Xaddress - x)==width ) // 如果水平坐标达到了字符宽度，则退出当前循环,进入下一行的绘制		
				{											 
					Xaddress = x;				                 
					break;
				}
			}	
			pImage++;			
		}
      if( BuffCount == Buff_Height*width  )  // 达到缓冲区所能容纳的最大行数时
      {
         BuffCount = 0; // 缓冲区计数清0

         LCD_SetAddress( x, Yaddress , x+width-1, Yaddress+Buff_Height-1);	// 设置坐标	
         LCD_WriteBuff(LCD_Buff,width*Buff_Height);          // 写入显存     

         Yaddress = Yaddress+Buff_Height;    // 计算行偏移，开始写入下一部分数据
      }     
      if( (i+1)== height ) // 到了最后一行时
      {
         LCD_SetAddress( x, Yaddress , x+width-1,i+y);	   // 设置坐标	
         LCD_WriteBuff(LCD_Buff,width*(i+1+y-Yaddress));    // 写入显存     
      }
	}	
}


/****************************************************************************************************************************************
*	函 数 名:	LCD_DisplayImage565
*
*	入口参数:	x		 - 起始水平坐标
*					y		 - 起始垂直坐标
*					width	 - 图像宽度（像素）
*					height	 - 图像高度（像素）
*					pImage	 - 图像数据首地址，每个像素 2 字节，RGB565 格式，逐行排列
*
*	函数功能:	显示一张 RGB565 彩色图像（摄像头等采集到的图像可直接传入显示）
*
*	说    明:	1. 与 LCD_DrawImage 的区别：本函数每像素 2 字节的彩色数据（RGB565），
*					   LCD_DrawImage 是每像素 1 位的单色字模。
*					2. 不需要中间缓冲区，直接把传入的数据分批写入显存，速度快。
*					3. pImage 的数据顺序为逐行、每行从左到右，没有行间填充。
*					4. 若图像超出屏幕范围，只显示屏幕内的部分，不会越界。
*
*****************************************************************************************************************************************/

void LCD_DisplayImage565(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint16_t *pImage)
{
	uint32_t total_pixel;		// 图像总像素数
	uint32_t done_pixel = 0;	// 已写入的像素数
	uint32_t chunk_pixel;		// 本批写入的像素数
	uint16_t draw_width;		// 实际可显示的宽度
	uint16_t draw_height;		// 实际可显示的高度

	if(NULL == pImage)	return;					// 空指针保护
	if(0 == width || 0 == height)	return;		// 宽高为0直接返回

	// 裁剪到屏幕范围内，避免写入越界
	draw_width  = width;
	draw_height = height;
	if((uint32_t)x + draw_width > LCD_Width)	draw_width  = (uint16_t)(LCD_Width  - x);
	if((uint32_t)y + draw_height > LCD_Height)	draw_height = (uint16_t)(LCD_Height - y);
	if(0 == draw_width || 0 == draw_height)	return;	// 起点已在屏幕外

	// 每批写入的行数按"不超过 LCD_IMG_CHUNK 个像素"和"不超过剩余行数"取小，
	// 这样每次 LCD_SetAddress 之后都能尽量多写，减少设置窗口的次数
	total_pixel = (uint32_t)draw_width * draw_height;

	while(done_pixel < total_pixel)
	{
		// 本批像素数：先按上限取，再按剩余像素数和整行对齐
		chunk_pixel = LCD_IMG_CHUNK;
		if(chunk_pixel > total_pixel - done_pixel)
		{
			chunk_pixel = total_pixel - done_pixel;
		}
		chunk_pixel = chunk_pixel / draw_width * draw_width;	// 向下取整到整行
		if(0 == chunk_pixel)									// 剩余不足一行时按剩余写
		{
			chunk_pixel = total_pixel - done_pixel;
		}

		LCD_SetAddress(x, (uint16_t)(y + done_pixel / draw_width),
		               (uint16_t)(x + draw_width - 1),
		               (uint16_t)(y + (done_pixel + chunk_pixel) / draw_width - 1));	// 设置本批的窗口

		LCD_WriteBuff((uint16_t *)(pImage + done_pixel), (uint16_t)chunk_pixel);		// 写入显存

		done_pixel += chunk_pixel;
	}
}



/* Gray8 -> RGB565 lookup: keep the SPI stream continuous without a frame-sized RGB buffer. */
static uint16_t gray565(uint8_t v)
{
    return (uint16_t)(((v & 248U)<<8) | ((v & 252U)<<3) | (v>>3));
}


/*****************************************************************************************
* Gray8 display: set one window and stream RGB565 pixels in a single transaction.
* image is row-major Gray8 with source stride width; clipping keeps that original stride.
* This blocking API uses the same 21 MHz SPI setting as the existing display functions.
*****************************************************************************************/
void LCD_DisplayGray8(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t *image)
{
    uint16_t draw_width, draw_height;
    uint16_t row_index, col;
    const uint8_t *row;

    if ((NULL == image) || (0 == width) || (0 == height)
        || (x >= LCD_Width) || (y >= LCD_Height))
    {
        return;
    }

    draw_width = width;
    draw_height = height;
    if (draw_width > LCD_Width - x) { draw_width = (uint16_t)(LCD_Width - x); }
    if (draw_height > LCD_Height - y) { draw_height = (uint16_t)(LCD_Height - y); }

#if LCD_SPI_3WIRE
    {
        uint8_t d[8], o[9];
        uint8_t k = 0U, j;
        uint16_t pixel;

        LCD_SetAddress(x, y, (uint16_t)(x + draw_width - 1), (uint16_t)(y + draw_height - 1));
        LCD_CS_L;
        for (row_index = 0; row_index < draw_height; row_index++)
        {
            row = image + (uint32_t)row_index * width;
            for (col = 0; col < draw_width; col++)
            {
                pixel = gray565(row[col]);
                d[k++] = (uint8_t)(pixel >> 8);
                d[k++] = (uint8_t)pixel;
                if (k == 8U)
                {
                    LCD_3Wire_PackData8(d, o);
                    for (j = 0U; j < 9U; j++)
                    {
                        while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
                        LCD_SPI->DR = o[j];
                    }
                    k = 0U;
                }
            }
        }
        while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
        LCD_CS_H;
        if (k > 0U)
        {
            for (j = 0U; j < k; j++) LCD_3Wire_SendByte(1U, d[j]);
        }
    }
#else
    LCD_SetAddress(x, y, (uint16_t)(x + draw_width - 1), (uint16_t)(y + draw_height - 1));
    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 |= SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
    LCD_CS_L;

    for (row_index = 0; row_index < draw_height; row_index++)
    {
        row = image + (uint32_t)row_index * width;
        for (col = 0; col < draw_width; col++)
        {
            LCD_SPI->DR = gray565(row[col]);
            while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
        }
    }

    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_CS_H;
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 &= ~SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
#endif
}

/* 在每行像素流中连接相邻有效边线；仅在显示副本上着色。 */
static void LCD_EdgeSpan(const int16_t *edge, uint16_t row, uint16_t width,
                         uint16_t height, uint16_t radius, int *lo, int *hi)
{
    int center, join;
    *lo=1; *hi=0;
    if (edge==NULL || edge[row]<0 || edge[row]>=width) { return; }
    center=edge[row]; *lo=center; *hi=center;
    if (row>0 && edge[row-1]>=0 && edge[row-1]<width) {
        join=(center+edge[row-1])/2;
        if (join<*lo) { *lo=join; }
        if (join>*hi) { *hi=join; }
    }
    if (row+1<height && edge[row+1]>=0 && edge[row+1]<width) {
        join=(center+edge[row+1])/2;
        if (join<*lo) { *lo=join; }
        if (join>*hi) { *hi=join; }
    }
    *lo-=(int)radius; *hi+=(int)radius;
}

void LCD_DisplayGray8Edges(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                          const uint8_t *image, const int16_t *left, const int16_t *right,
                          uint16_t left_color, uint16_t right_color, uint16_t radius)
{
    uint16_t draw_width, draw_height;
    uint16_t row_index, col;
    const uint8_t *row;
    int left_lo, left_hi, right_lo, right_hi;
    uint16_t pixel;

    if ((NULL == image) || (0 == width) || (0 == height)
        || (x >= LCD_Width) || (y >= LCD_Height))
    {
        return;
    }

    draw_width = width;
    draw_height = height;
    if (draw_width > LCD_Width - x) { draw_width = (uint16_t)(LCD_Width - x); }
    if (draw_height > LCD_Height - y) { draw_height = (uint16_t)(LCD_Height - y); }

    LCD_SetAddress(x, y, (uint16_t)(x + draw_width - 1), (uint16_t)(y + draw_height - 1));
    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 |= SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
    LCD_CS_L;

    for (row_index = 0; row_index < draw_height; row_index++)
    {
        row = image + (uint32_t)row_index * width;
        LCD_EdgeSpan(left,row_index,width,height,radius,&left_lo,&left_hi);
        LCD_EdgeSpan(right,row_index,width,height,radius,&right_lo,&right_hi);
        for (col = 0; col < draw_width; col++)
        {
            pixel=gray565(row[col]);
            if ((int)col>=left_lo && (int)col<=left_hi) { pixel=left_color; }
            if ((int)col>=right_lo && (int)col<=right_hi) { pixel=right_color; }
            LCD_SPI->DR = pixel;
            while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
        }
    }

    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_CS_H;
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 &= ~SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
}

/* SPI3 TX: DMA1 stream 5/channel 0. Camera uses DMA2 stream 1.
 * Two SRAM rows: DMA reads one while CPU builds the next. Never DMA from CCM. */
#define LCD_DMA_FLAGS (DMA_HIFCR_CTCIF5 | DMA_HIFCR_CHTIF5 | DMA_HIFCR_CTEIF5 | DMA_HIFCR_CDMEIF5 | DMA_HIFCR_CFEIF5)
#define LCD_DMA_ERRORS (DMA_HISR_TEIF5 | DMA_HISR_DMEIF5)
static uint16_t lcd_dma_rows[2][LCD_Width];
static uint32_t lcd_dma_errors,lcd_dma_fifo_events,lcd_dma_last_status;
static uint8_t lcd_dma_fallback;

uint32_t LCD_GetDmaErrors(void) { return lcd_dma_errors; }
uint32_t LCD_GetDmaLastStatus(void) { return lcd_dma_last_status; }
uint8_t LCD_IsDmaFallback(void) { return lcd_dma_fallback; }

static void LCD_BinaryDmaStart(const uint16_t *pixels,uint16_t count)
{
    /* Arm DMA with requests OFF, then enable SPI requests. Avoid a request
     * against a disabled/empty stream at each row boundary. */
    LCD_SPI->CR2&=~SPI_CR2_TXDMAEN;
    DMA1->HIFCR=LCD_DMA_FLAGS;
    DMA1_Stream5->M0AR=(uint32_t)pixels;
    DMA1_Stream5->NDTR=count;
    __DMB();
    DMA1_Stream5->CR|=DMA_SxCR_EN;
    LCD_SPI->CR2|=SPI_CR2_TXDMAEN;
}

static int LCD_BinaryDmaWait(void)
{
    uint32_t started=DWT->CYCCNT,status;
    for (;;) {
        status=DMA1->HISR;
        if (status & LCD_DMA_ERRORS) { break; }
        /* FEIF underrun does not itself mean lost pixels (RM0090 10.3.19).
         * A live stream may recover; a stopped incomplete stream cannot. */
        if (status & DMA_HISR_FEIF5) {
            ++lcd_dma_fifo_events;
            DMA1->HIFCR=DMA_HIFCR_CFEIF5;
            if (!(DMA1_Stream5->CR & DMA_SxCR_EN) && DMA1_Stream5->NDTR) { break; }
        }
        if ((status & DMA_HISR_TCIF5) && !DMA1_Stream5->NDTR) {
            LCD_SPI->CR2&=~SPI_CR2_TXDMAEN;
            while (DMA1_Stream5->CR & DMA_SxCR_EN);
            __DMB();return 1;
        }
        if ((uint32_t)(DWT->CYCCNT-started)>=SystemCoreClock/100U) {
            status|=0x80000000U;break;
        }
    }
    ++lcd_dma_errors;lcd_dma_last_status=status;lcd_dma_fallback=1U;
    LCD_SPI->CR2&=~SPI_CR2_TXDMAEN;
    DMA1_Stream5->CR&=~DMA_SxCR_EN;
    while (DMA1_Stream5->CR & DMA_SxCR_EN);
    return 0;
}

static void LCD_BinaryRow(uint16_t *pixels,const uint8_t *image,uint16_t row_index,
    uint16_t width,uint16_t height,uint16_t draw_width,const int16_t *left,
    const int16_t *right,const int16_t *middle,uint16_t left_color,uint16_t right_color,
    uint16_t middle_color,uint16_t radius,uint8_t threshold)
{
    const uint8_t *row=image+(uint32_t)row_index*width;
    int left_lo,left_hi,right_lo,right_hi,middle_lo,middle_hi;
    uint16_t col;
    LCD_EdgeSpan(left,row_index,width,height,radius,&left_lo,&left_hi);
    LCD_EdgeSpan(right,row_index,width,height,radius,&right_lo,&right_hi);
    LCD_EdgeSpan(middle,row_index,width,height,0U,&middle_lo,&middle_hi);
    for (col=0;col<draw_width;col++) {
        uint16_t pixel=row[col]>threshold ? 0xFFFFU:0U;
        if ((int)col>=left_lo && (int)col<=left_hi) { pixel=left_color; }
        if ((int)col>=right_lo && (int)col<=right_hi) { pixel=right_color; }
        if ((int)col>=middle_lo && (int)col<=middle_hi) { pixel=middle_color; }
        pixels[col]=pixel;
    }
}

static void LCD_BinaryWindowBegin(uint16_t x,uint16_t y,uint16_t width,uint16_t height)
{
    LCD_SetAddress(x,y,(uint16_t)(x+width-1),(uint16_t)(y+height-1));
    while (!(LCD_SPI->SR & SPI_I2S_FLAG_TXE));
    while (LCD_SPI->SR & SPI_I2S_FLAG_BSY);
    LCD_SPI->CR1&=~SPI_CR1_SPE;
    LCD_SPI->CR1|=SPI_CR1_DFF;
    LCD_SPI->CR1|=SPI_CR1_SPE;
    LCD_CS_L;
}

static void LCD_BinaryWindowEnd(void)
{
    LCD_SPI->CR2&=~SPI_CR2_TXDMAEN;
    /* TC only means the DMA wrote DR. Wait TXE first, then BSY (RM0090). */
    while (!(LCD_SPI->SR & SPI_I2S_FLAG_TXE));
    while (LCD_SPI->SR & SPI_I2S_FLAG_BSY);
    LCD_CS_H;
    LCD_SPI->CR1&=~SPI_CR1_SPE;
    LCD_SPI->CR1&=~SPI_CR1_DFF;
    LCD_SPI->CR1|=SPI_CR1_SPE;
}

void LCD_DisplayBinary8Lines(uint16_t x,uint16_t y,uint16_t width,uint16_t height,
    const uint8_t *image,const int16_t *left,const int16_t *right,const int16_t *middle,
    uint16_t left_color,uint16_t right_color,uint16_t middle_color,uint16_t radius,uint8_t threshold)
{
    uint16_t draw_width,draw_height,row_index,col;
    uint16_t *pixels;
    int completed=1;
    if (!image || !width || !height || x>=LCD_Width || y>=LCD_Height) { return; }
    draw_width=width;draw_height=height;
    if (draw_width>LCD_Width-x) { draw_width=(uint16_t)(LCD_Width-x); }
    if (draw_height>LCD_Height-y) { draw_height=(uint16_t)(LCD_Height-y); }
    if (!lcd_dma_fallback) {
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1,ENABLE);
        CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
        LCD_SPI->CR2&=~SPI_CR2_TXDMAEN;
        DMA1_Stream5->CR&=~DMA_SxCR_EN;
        while (DMA1_Stream5->CR & DMA_SxCR_EN);
        DMA1_Stream5->CR=DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 |
                        DMA_SxCR_MSIZE_0 | DMA_SxCR_PL_0;
        DMA1_Stream5->FCR=DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_0; /* FIFO, half full, single bursts */
        DMA1_Stream5->PAR=(uint32_t)&LCD_SPI->DR;
        LCD_BinaryWindowBegin(x,y,draw_width,draw_height);
        for (row_index=0;row_index<draw_height;row_index++) {
            pixels=lcd_dma_rows[row_index & 1U];
            LCD_BinaryRow(pixels,image,row_index,width,height,draw_width,left,right,middle,
                left_color,right_color,middle_color,radius,threshold);
            if (row_index && !LCD_BinaryDmaWait()) { completed=0;break; }
            LCD_BinaryDmaStart(pixels,draw_width);
        }
        if (completed) { completed=LCD_BinaryDmaWait(); }
        LCD_BinaryWindowEnd();
        if (completed) { return; }
    }
    /* DMA failed or was previously rejected on this boot: re-open the WHOLE
     * window and stream this same frame via CPU. Never leave a partial image.
     * Overlays remain merged; no per-point windows or image filters. */
    LCD_BinaryWindowBegin(x,y,draw_width,draw_height);
    pixels=lcd_dma_rows[0];
    for (row_index=0;row_index<draw_height;row_index++) {
        LCD_BinaryRow(pixels,image,row_index,width,height,draw_width,left,right,middle,
            left_color,right_color,middle_color,radius,threshold);
        for (col=0;col<draw_width;col++) {
            while (!(LCD_SPI->SR & SPI_I2S_FLAG_TXE));
            LCD_SPI->DR=pixels[col];
        }
    }
    LCD_BinaryWindowEnd();
}

/* 灰度行：实拍灰度经 LUT 转 RGB565，再叠加三条线；供 LCD_DisplayGray8Lines 使用。
 * 与 LCD_BinaryRow 的区别只有底图：这里保留真实灰度，不做阈值化。 */
static void LCD_GrayLinesRow(uint16_t *pixels,const uint8_t *image,uint16_t row_index,
    uint16_t width,uint16_t height,uint16_t draw_width,const int16_t *left,
    const int16_t *right,const int16_t *middle,uint16_t left_color,uint16_t right_color,
    uint16_t middle_color,uint16_t radius)
{
    const uint8_t *row=image+(uint32_t)row_index*width;
    int left_lo,left_hi,right_lo,right_hi,middle_lo,middle_hi;
    uint16_t col;
    LCD_EdgeSpan(left,row_index,width,height,radius,&left_lo,&left_hi);
    LCD_EdgeSpan(right,row_index,width,height,radius,&right_lo,&right_hi);
    LCD_EdgeSpan(middle,row_index,width,height,0U,&middle_lo,&middle_hi);
    for (col=0;col<draw_width;col++) {
        uint16_t pixel=gray565(row[col]);
        if ((int)col>=left_lo && (int)col<=left_hi) { pixel=left_color; }
        if ((int)col>=right_lo && (int)col<=right_hi) { pixel=right_color; }
        if ((int)col>=middle_lo && (int)col<=middle_hi) { pixel=middle_color; }
        pixels[col]=pixel;
    }
}

/* 灰度图 + 三线：与 LCD_DisplayBinary8Lines 相同的 DMA 行流送骨架，
 * 只是每行底图换成真实灰度；DMA 失败时退回整帧 CPU 流送，不保留半张图。 */
void LCD_DisplayGray8Lines(uint16_t x,uint16_t y,uint16_t width,uint16_t height,
    const uint8_t *image,const int16_t *left,const int16_t *right,const int16_t *middle,
    uint16_t left_color,uint16_t right_color,uint16_t middle_color,uint16_t radius)
{
    uint16_t draw_width,draw_height,row_index,col;
    uint16_t *pixels;
    int completed=1;
    if (!image || !width || !height || x>=LCD_Width || y>=LCD_Height) { return; }
    draw_width=width;draw_height=height;
    if (draw_width>LCD_Width-x) { draw_width=(uint16_t)(LCD_Width-x); }
    if (draw_height>LCD_Height-y) { draw_height=(uint16_t)(LCD_Height-y); }
    if (!lcd_dma_fallback) {
        RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA1,ENABLE);
        CoreDebug->DEMCR|=CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CTRL|=DWT_CTRL_CYCCNTENA_Msk;
        LCD_SPI->CR2&=~SPI_CR2_TXDMAEN;
        DMA1_Stream5->CR&=~DMA_SxCR_EN;
        while (DMA1_Stream5->CR & DMA_SxCR_EN);
        DMA1_Stream5->CR=DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 |
                        DMA_SxCR_MSIZE_0 | DMA_SxCR_PL_0;
        DMA1_Stream5->FCR=DMA_SxFCR_DMDIS | DMA_SxFCR_FTH_0;
        DMA1_Stream5->PAR=(uint32_t)&LCD_SPI->DR;
        LCD_BinaryWindowBegin(x,y,draw_width,draw_height);
        for (row_index=0;row_index<draw_height;row_index++) {
            pixels=lcd_dma_rows[row_index & 1U];
            LCD_GrayLinesRow(pixels,image,row_index,width,height,draw_width,left,right,middle,
                left_color,right_color,middle_color,radius);
            if (row_index && !LCD_BinaryDmaWait()) { completed=0;break; }
            LCD_BinaryDmaStart(pixels,draw_width);
        }
        if (completed) { completed=LCD_BinaryDmaWait(); }
        LCD_BinaryWindowEnd();
        if (completed) { return; }
    }
    /* DMA 失败或本次上电已判失败：重开完整窗口，用 CPU 重画同一帧。 */
    LCD_BinaryWindowBegin(x,y,draw_width,draw_height);
    pixels=lcd_dma_rows[0];
    for (row_index=0;row_index<draw_height;row_index++) {
        LCD_GrayLinesRow(pixels,image,row_index,width,height,draw_width,left,right,middle,
            left_color,right_color,middle_color,radius);
        for (col=0;col<draw_width;col++) {
            while (!(LCD_SPI->SR & SPI_I2S_FLAG_TXE));
            LCD_SPI->DR=pixels[col];
        }
    }
    LCD_BinaryWindowEnd();
}

/* Binary view uses the same threshold and 3-pixel majority as detection.
 * Streaming conversion preserves Gray8, stride and existing edge joins. */
void LCD_DisplayBinary8Edges(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                          const uint8_t *image, const int16_t *left, const int16_t *right,
                          uint16_t left_color, uint16_t right_color, uint16_t radius, uint8_t threshold, uint8_t filter_pixels)
{
    uint16_t draw_width, draw_height;
    uint16_t row_index, col;
    const uint8_t *row;
    int left_lo, left_hi, right_lo, right_hi;
    uint16_t pixel;

    if ((NULL == image) || (0 == width) || (0 == height)
        || (x >= LCD_Width) || (y >= LCD_Height))
    {
        return;
    }

    draw_width = width;
    draw_height = height;
    if (draw_width > LCD_Width - x) { draw_width = (uint16_t)(LCD_Width - x); }
    if (draw_height > LCD_Height - y) { draw_height = (uint16_t)(LCD_Height - y); }

    LCD_SetAddress(x, y, (uint16_t)(x + draw_width - 1), (uint16_t)(y + draw_height - 1));
    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 |= SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
    LCD_CS_L;

    for (row_index = 0; row_index < draw_height; row_index++)
    {
        row = image + (uint32_t)row_index * width;
        LCD_EdgeSpan(left,row_index,width,height,radius,&left_lo,&left_hi);
        LCD_EdgeSpan(right,row_index,width,height,radius,&right_lo,&right_hi);
        for (col = 0; col < draw_width; col++)
        {
            if (filter_pixels==3U) {
                unsigned a=row[col?col-1U:0U]>threshold;
                unsigned b=row[col]>threshold;
                unsigned c=row[col+1U<width?col+1U:width-1U]>threshold;
                pixel=a+b+c>=2U ? 0xFFFFU:0x0000U;
            } else { pixel=row[col]>threshold ? 0xFFFFU:0x0000U; }
            if ((int)col>=left_lo && (int)col<=left_hi) { pixel=left_color; }
            if ((int)col>=right_lo && (int)col<=right_hi) { pixel=right_color; }
            LCD_SPI->DR = pixel;
            while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
        }
    }

    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_CS_H;
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 &= ~SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
}

/*****************************************************************************************
* Gray8 display with rotation: four directions selectable.
* 方向定义在 lcd_spi_154.h：LCD_ROT_0 / LCD_ROT_90 / LCD_ROT_180 / LCD_ROT_270。
*
* 源缓冲是行主序、行距 = 帧宽 width，所以按「源下标 = 源行 * width + 源列」取数：
*   90° （图像内容顺时针）：源行 = width - 1 - 目标列，源列 = 目标行
*   270°（图像内容逆时针）：源行 = 目标行，          源列 = width - 1 - 目标行
* 因此 90/270 会交换长宽：160x120 的完整视野旋转后占 120x160 像素。
*
* 显存窗口按**面板整宽**打开，每行写满 LCD_Width 个像素：
*   [ 左黑边 x 列 ][ rot_width 个图像像素 ][ 右黑边补齐 ]
* ST7789 部分显示模式下，一行写入的像素数必须等于窗口宽度（面板整宽），行计数器才会回到
* 下一行行首；只写图像宽度（这里 120）在实板上会出现细横纹。
* 目标矩形必须完整落在屏幕内，越界直接不画（本函数不做裁剪）。
*****************************************************************************************/
void LCD_DisplayGray8Rotated(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                             const uint8_t *image, uint8_t rotation)
{
    uint16_t rot_width, rot_height;
    uint16_t row, col;
    uint16_t right;
    uint32_t source_index;

    if ((NULL == image) || (0 == width) || (0 == height)) { return; }
    if (rotation > LCD_ROT_270) { rotation = LCD_ROT_0; }

    /* 90/270 swap the axes; the rotated rectangle must fit inside the panel. */
    if ((LCD_ROT_90 == rotation) || (LCD_ROT_270 == rotation))
    {
        rot_width  = height;
        rot_height = width;
    }
    else
    {
        rot_width  = width;
        rot_height = height;
    }

    if ((uint32_t)x + rot_width  > LCD_Width)  { return; }
    if ((uint32_t)y + rot_height > LCD_Height) { return; }

    right = (uint16_t)(LCD_Width - (uint32_t)x - rot_width);

#if LCD_SPI_3WIRE
    {
        /* 3 线 9 位：整宽 240 像素一行连续发送，每 4 个像素（8 字节）打包成 9 字节 */
        uint8_t d[8], o[9];
        uint8_t k = 0U, j;
        uint16_t pixel, dst_col, c;

        (void)right; (void)col;
        LCD_SetAddress(0, y, (uint16_t)(LCD_Width - 1U), (uint16_t)(y + rot_height - 1U));
        LCD_CS_L;
        for (row = 0; row < rot_height; row++)
        {
            for (dst_col = 0; dst_col < (uint16_t)LCD_Width; dst_col++)
            {
                pixel = 0U;                     /* 左右黑边 */
                if (dst_col >= x && dst_col < (uint16_t)(x + rot_width))
                {
                    c = (uint16_t)(dst_col - x);
                    if (LCD_ROT_0 == rotation)
                    {
                        source_index = (uint32_t)row * width + c;
                    }
                    else if (LCD_ROT_180 == rotation)
                    {
                        source_index = (uint32_t)(height - 1U - row) * width + (width - 1U - c);
                    }
                    else if (LCD_ROT_90 == rotation)
                    {
                        source_index = (uint32_t)(width - 1U - c) * width + row;
                    }
                    else
                    {
                        source_index = (uint32_t)c * width + (width - 1U - row);
                    }
                    pixel = gray565(image[source_index]);
                }

                d[k++] = (uint8_t)(pixel >> 8);
                d[k++] = (uint8_t)pixel;
                if (k == 8U)
                {
                    LCD_3Wire_PackData8(d, o);
                    for (j = 0U; j < 9U; j++)
                    {
                        while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
                        LCD_SPI->DR = o[j];
                    }
                    k = 0U;
                }
            }
        }
        while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
        LCD_CS_H;
        if (k > 0U)
        {
            for (j = 0U; j < k; j++) LCD_3Wire_SendByte(1U, d[j]);
        }
    }
#else
    /* 整宽、整块只开一次窗口；之后每行写满 LCD_Width 个像素 */
    LCD_SetAddress(0, y, (uint16_t)(LCD_Width - 1U), (uint16_t)(y + rot_height - 1U));
    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 |= SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
    LCD_CS_L;

    for (row = 0; row < rot_height; row++)
    {
        for (col = 0; col < x; col++)
        {
            LCD_SPI->DR = 0;
            while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
        }

        for (col = 0; col < rot_width; col++)
        {
            if (LCD_ROT_0 == rotation)
            {
                source_index = (uint32_t)row * width + col;
            }
            else if (LCD_ROT_180 == rotation)
            {
                source_index = (uint32_t)(height - 1U - row) * width + (width - 1U - col);
            }
            else if (LCD_ROT_90 == rotation)
            {
                /* 源行 = 源宽 - 1 - 目标列，源列 = 目标行。 */
                source_index = (uint32_t)(width - 1U - col) * width + row;
            }
            else
            {
                /* 源行 = 目标行，源列 = 源宽 - 1 - 目标行。 */
                source_index = (uint32_t)col * width + (width - 1U - row);
            }
            LCD_SPI->DR = gray565(image[source_index]);
            while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
        }

        for (col = 0; col < right; col++)
        {
            LCD_SPI->DR = 0;
            while ((LCD_SPI->SR & SPI_I2S_FLAG_TXE) == 0);
        }
    }

    while ((LCD_SPI->SR & SPI_I2S_FLAG_BSY) != RESET);
    LCD_CS_H;
    LCD_SPI->CR1 &= ~SPI_CR1_SPE;
    LCD_SPI->CR1 &= ~SPI_CR1_DFF;
    LCD_SPI->CR1 |= SPI_CR1_SPE;
#endif
}

void LCD_ShowGray8(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t *image)
{
    uint8_t rotation = LCD_IMAGE_ROTATION;
    uint16_t rot_width, rot_height;

    if ((NULL == image) || (0 == width) || (0 == height)) { return; }
    if (rotation > LCD_ROT_270) { rotation = LCD_ROT_0; }

    if ((LCD_ROT_90 == rotation) || (LCD_ROT_270 == rotation))
    {
        rot_width  = height;
        rot_height = width;
    }
    else
    {
        rot_width  = width;
        rot_height = height;
    }
    if ((uint32_t)x + rot_width > LCD_Width)  { return; }
    if ((uint32_t)y + rot_height > LCD_Height) { return; }

    LCD_DisplayGray8Rotated(x, y, width, height, image, rotation);
}
