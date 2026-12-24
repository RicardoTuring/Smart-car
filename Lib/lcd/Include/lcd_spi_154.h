#ifndef 	__LCD_SPI_154_H
#define	__LCD_SPI_154_H

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdio.h>

#include "lcd_fonts.h"		// 图片和字库文件不是必须，用户可自行删减
#include	"lcd_image.h" 


/*----------------------------------------------- 参数宏 -------------------------------------------*/

#define LCD_Width     240		// LCD的像素长度
#define LCD_Height    240		// LCD的像素宽度

// 显示方向参数
// 使用示例：LCD_SetDirection(Direction_H) 设置屏幕横屏显示
#define	Direction_H				0					//LCD横屏显示
#define	Direction_H_Flip	   1					//LCD横屏显示,上下翻转
#define	Direction_V				2					//LCD竖屏显示 
#define	Direction_V_Flip	   3					//LCD竖屏显示,上下翻转 

// Gray8 图像旋转方向（LCD_DisplayGray8Rotated 的 rotation 参数）
// 使用示例：LCD_DisplayGray8Rotated(60, 40, 160, 120, cam_buffer, LCD_ROT_90);
// 0/180 不改变长宽；90/270 交换长宽，160x120 的完整视野占 120x160 像素。
#define	LCD_ROT_0				0					//不旋转，按源数据顺序显示
#define	LCD_ROT_90				1					//顺时针旋转90度（源左上角落在屏幕右上角）
#define	LCD_ROT_180				2					//旋转180度，画面上下左右都翻转
#define	LCD_ROT_270				3					//逆时针旋转90度（源左上角落在屏幕左下角）

// 摄像头图像显示方向，LCD_ShowGray8 使用：画面方向不对就改这里，重新编译即可。
// 90 与 270 会交换长宽，160x120 的完整视野旋转后占 120x160。
#define	LCD_IMAGE_ROTATION		LCD_ROT_90

// 设置变量显示时多余位补0还是补空格
// 只有 LCD_DisplayNumber() 显示整数 和 LCD_DisplayDecimals()显示小数 这两个函数用到
// 使用示例： LCD_ShowNumMode(Fill_Zero) 设置多余位填充0，例如 123 可以显示为 000123
#define  Fill_Zero  0		//填充0
#define  Fill_Space 1		//填充空格
/*------------------------------ SPI 接口模式（按屏幕接线选择，重要） ------------------------------
 * 当前实车方案（鹿小班 1.54 寸 240x240 ST7789 模块，4 线 SPI，10 针 FPC 排线直插核心板）：
 *   10 针 FPC 排线一端插屏幕“鹿小班”转接板（丝印 10..1），另一端插核心板白色 FPC 座“SPI-LCD”。
 *   屏幕转接板 8 个测试焊盘（未焊排针，仅用来看信号定义）：
 *   3V3 / GND / SCL / GND / SDA / DC / CS / BL（没有 RES，靠 SWRESET 软件复位）
 *   对应 STM32（与核心板 FPC 座走线一致，来自原厂驱动 LXB）：
 *   SCL=PB3(SPI3_SCK)  SDA=PB5(SPI3_MOSI)  CS=PA15  DC=PD13  BL=PD12
 *   （核心板黄色 5 针排针 CLK/DIO/CS/GND/+5V 是同一组 SPI 信号的插线引出，FPC 方案不用它。）
 *
 * LCD_SPI_3WIRE = 0：4 线 SPI（当前默认，8 针/10 针 FPC 屏：SCL/SDA/DC/CS/BL）
 * LCD_SPI_3WIRE = 1：3 线 9 位 SPI（备用，仅适配只有 CLK/DIO/CS 的 5 针 1.54 寸屏）
 * 4 线模式使用 DC=PD13、BLK=PD12；3 线模式不占用这两个脚。
 * 带 DMA 行流送的 LCD_Display*Lines / *Edges 接口只支持 4 线模式。
 */
#define LCD_SPI_3WIRE	0


/*---------------------------------------- 常用颜色 ------------------------------------------------------

 1. 这里为了方便用户使用，定义的是24位 RGB888颜色，然后再通过代码自动转换成 16位 RGB565 的颜色
 2. 24位的颜色中，从高位到低位分别对应 R、G、B  3个颜色通道
 3. 用户可以在电脑用调色板获取24位RGB颜色，再将颜色输入LCD_SetColor()或LCD_SetBackColor()就可以显示出相应的颜色 
 */                                                  						
#define 	LCD_WHITE       0xFFFFFF	 // 纯白色
#define 	LCD_BLACK       0x000000    // 纯黑色
                        
#define 	LCD_BLUE        0x0000FF	 //	纯蓝色
#define 	LCD_GREEN       0x00FF00    //	纯绿色
#define 	LCD_RED         0xFF0000    //	纯红色
#define 	LCD_CYAN        0x00FFFF    //	蓝绿色
#define 	LCD_MAGENTA     0xFF00FF    //	紫红色
#define 	LCD_YELLOW      0xFFFF00    //	黄色
#define 	LCD_GREY        0x2C2C2C    //	灰色
												
#define 	LIGHT_BLUE      0x8080FF    //	亮蓝色
#define 	LIGHT_GREEN     0x80FF80    //	亮绿色
#define 	LIGHT_RED       0xFF8080    //	亮红色
#define 	LIGHT_CYAN      0x80FFFF    //	亮蓝绿色
#define 	LIGHT_MAGENTA   0xFF80FF    //	亮紫红色
#define 	LIGHT_YELLOW    0xFFFF80    //	亮黄色
#define 	LIGHT_GREY      0xA3A3A3    //	亮灰色
												
#define 	DARK_BLUE       0x000080    //	暗蓝色
#define 	DARK_GREEN      0x008000    //	暗绿色
#define 	DARK_RED        0x800000    //	暗红色
#define 	DARK_CYAN       0x008080    //	暗蓝绿色
#define 	DARK_MAGENTA    0x800080    //	暗紫红色
#define 	DARK_YELLOW     0x808000    //	暗黄色
#define 	DARK_GREY       0x404040    //	暗灰色


/*------------------------------------------------ 函数声明 ----------------------------------------------*/

void  SPI_LCD_Init(void);      // 液晶屏以及SPI初始化   
void  LCD_Clear(void);			 // 清屏函数
void  LCD_ClearRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height);	// 局部清屏函数

void  LCD_SetAddress(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2);	// 设置坐标		
void  LCD_SetColor(uint32_t Color); 				   //	设置画笔颜色
void  LCD_SetBackColor(uint32_t Color);  				//	设置背景颜色
void  LCD_SetDirection(uint8_t direction);  	      //	设置显示方向

//>>>>>	显示ASCII字符
void  LCD_SetAsciiFont(pFONT *fonts);										//	设置ASCII字体
void 	LCD_DisplayChar(uint16_t x, uint16_t y,uint8_t c);				//	显示单个ASCII字符
void 	LCD_DisplayString( uint16_t x, uint16_t y, char *p);	 		//	显示ASCII字符串

//>>>>>	显示中文字符，包括ASCII码
void 	LCD_SetTextFont(pFONT *fonts);										// 设置文本字体，包括中文和ASCII字体
void 	LCD_DisplayChinese(uint16_t x, uint16_t y, char *pText);		// 显示单个汉字
void 	LCD_DisplayText(uint16_t x, uint16_t y, char *pText) ;		// 显示字符串，包括中文和ASCII字符

//>>>>>	显示整数或小数
void  LCD_ShowNumMode(uint8_t mode);		// 设置变量显示模式，多余位填充空格还是填充0
void  LCD_DisplayNumber( uint16_t x, uint16_t y, int32_t number,uint8_t len) ;					// 显示整数
void  LCD_DisplayDecimals( uint16_t x, uint16_t y, double number,uint8_t len,uint8_t decs);	// 显示小数

//>>>>>	2D图形函数
void  LCD_DrawPoint(uint16_t x,uint16_t y,uint32_t color);   	//画点

void  LCD_DrawLine_V(uint16_t x, uint16_t y, uint16_t height);          // 画垂直线
void  LCD_DrawLine_H(uint16_t x, uint16_t y, uint16_t width);           // 画水平线
void  LCD_DrawLine(uint16_t x1, uint16_t y1, uint16_t x2, uint16_t y2);	// 两点之间画线

void  LCD_DrawRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height);			//画矩形
void  LCD_DrawCircle(uint16_t x, uint16_t y, uint16_t r);									//画圆
void  LCD_DrawEllipse(int x, int y, int r1, int r2);											//画椭圆

//>>>>>	区域填充函数
void  LCD_FillRect(uint16_t x, uint16_t y, uint16_t width, uint16_t height);			//填充矩形
void  LCD_FillCircle(uint16_t x, uint16_t y, uint16_t r);									//填充圆

//>>>>>	绘制单色图片
void 	LCD_DrawImage(uint16_t x,uint16_t y,uint16_t width,uint16_t height,const uint8_t *pImage)  ;

//>>>>>	显示RGB565彩色图像（摄像头等采集数据直接显示）
void  LCD_DisplayImage565(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint16_t *pImage);

// Gray8 input (0 = black, 255 = white), source stride = width; clipped to the LCD.
// Uses one display window and a blocking RGB565 SPI stream; no full RGB frame buffer.
void  LCD_DisplayGray8(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t *image);
/* 流式灰度图+每行两条彩色边线，坐标为源图x；-1为无边线。
 * left/right可为空，非空时数组至少height个元素；颜色直接用RGB565。
 * 不修改image，不分配整帧彩色缓冲；相邻有效行连接，丢线处不跨越。
 */
void LCD_DisplayGray8Edges(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                          const uint8_t *image, const int16_t *left, const int16_t *right,
                          uint16_t left_color, uint16_t right_color, uint16_t radius);
/* Black/white view with optional majority-3 filter, overlays do not modify input. */
/* Direct binary + three connected overlays, SPI3 DMA, two SRAM row buffers.
 * middle contains pixel x coordinates; NULL omits that overlay. Blocking per frame. */
void LCD_DisplayBinary8Lines(uint16_t x,uint16_t y,uint16_t width,uint16_t height,
    const uint8_t *image,const int16_t *left,const int16_t *right,const int16_t *middle,
    uint16_t left_color,uint16_t right_color,uint16_t middle_color,uint16_t radius,uint8_t threshold);
/* 灰度图 + 左/右/中三条彩色线：实拍灰度图叠加循迹三条线，坐标为源图 x，-1 为不画。
 * 与 LCD_DisplayBinary8Lines 相同的行 DMA 流送（两行 SRAM 缓冲），不建整帧彩色缓冲。
 * middle 可为 NULL；颜色用 RGB565；radius 为左右边线的加粗半径（中线固定 1 像素）。 */
void LCD_DisplayGray8Lines(uint16_t x,uint16_t y,uint16_t width,uint16_t height,
    const uint8_t *image,const int16_t *left,const int16_t *right,const int16_t *middle,
    uint16_t left_color,uint16_t right_color,uint16_t middle_color,uint16_t radius);
uint32_t LCD_GetDmaErrors(void);
uint32_t LCD_GetDmaLastStatus(void);
uint8_t LCD_IsDmaFallback(void); /* 1: full-frame CPU stream after DMA failure, until reset */

void LCD_DisplayBinary8Edges(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                          const uint8_t *image, const int16_t *left, const int16_t *right,
                          uint16_t left_color, uint16_t right_color, uint16_t radius, uint8_t threshold, uint8_t filter_pixels);


// Gray8 显示并旋转：rotation 取 LCD_ROT_0/90/180/270，同样一趟流，无整帧中间缓冲。
// 90/270 时长宽互换，调用者给的 (x,y) 是旋转后矩形的左上角；越界不画（不做裁剪）。
void  LCD_DisplayGray8Rotated(uint16_t x, uint16_t y, uint16_t width, uint16_t height,
                              const uint8_t *image, uint8_t rotation);

// 逐飞 lcd_show_gray_image 风格入口：在 (x,y) 显示一帧 Gray8，方向由 LCD_IMAGE_ROTATION 决定。
// 需要手动指定方向时用上面的 LCD_DisplayGray8Rotated；越界不画。
void  LCD_ShowGray8(uint16_t x, uint16_t y, uint16_t width, uint16_t height, const uint8_t *image);

// LCD_DisplayImage565 每次写入显存的最大像素数（单位：像素，会自动向下取整到整行）
// 调大可减少设置显存窗口的次数，但单次搬运时间变长；调小则更"细水长流"
#define  LCD_IMG_CHUNK		(3840)

/*------------------------------------------------------  引脚配置宏 -------------------------------------------------*/	

#define 	LCD_SPI      SPI3				// LCD用到的是SPI3
#define	LCD_SPI_APBClock_Enable 	RCC_APB1PeriphClockCmd ( RCC_APB1Periph_SPI3,ENABLE ) 	// 使能外设时钟

#define 	LCD_SCK_PIN      		 			GPIO_Pin_3						// SCK引脚， 需要重定义SPI1的IO口复用
#define 	LCD_SCK_PORT     		 			GPIOB                 		// SCK引脚用到的端口  
#define 	GPIO_LCD_SCK_CLK      			RCC_AHB1Periph_GPIOB  		// SCK引脚IO口时钟
#define 	GPIO_LCD_SCK_PinSource       	GPIO_PinSource3
#define 	GPIO_LCD_SCK_AF              	GPIO_AF_SPI3

#define 	LCD_SDA_PIN      		 			GPIO_Pin_5						// SDA引脚， 需要重定义SPI1的IO口复用
#define 	LCD_SDA_PORT    		 			GPIOB                 		// SDA引脚用到的端口  
#define 	GPIO_LCD_SDA_CLK      			RCC_AHB1Periph_GPIOB  		// SDA引脚IO口时钟
#define 	GPIO_LCD_SDA_PinSource       	GPIO_PinSource5
#define 	GPIO_LCD_SDA_AF              	GPIO_AF_SPI3

#define 	LCD_CS_PIN       				GPIO_Pin_15							// CS片选引脚，低电平有效
#define 	LCD_CS_PORT      				GPIOA                 			// CS引脚用到的端口 
#define 	GPIO_LCD_CS_CLK     			RCC_AHB1Periph_GPIOA				// CS引脚IO口时钟

#define  LCD_DC_PIN						GPIO_Pin_13		         // 数据指令选择 引脚：核心板 FPC 座走线（原厂驱动）PD13
#define	LCD_DC_PORT						GPIOD									// 数据指令选择 GPIO端口
#define 	GPIO_LCD_DC_CLK     			RCC_AHB1Periph_GPIOD				// 数据指令选择 GPIO时钟 	

#define  LCD_Backlight_PIN				GPIO_Pin_12		         // 背光 引脚：核心板 FPC 座走线（原厂驱动）PD12
#define	LCD_Backlight_PORT			GPIOD									// 背光 GPIO端口
#define 	GPIO_LCD_Backlight_CLK     RCC_AHB1Periph_GPIOD				// 背光 GPIO时钟 	


/*--------------------------------------------------------- 控制宏 ---------------------------------------------------*/

// 因为片选引脚需要频繁操作，使用寄存器效率会高些
#define 	LCD_CS_H    		 	LCD_CS_PORT->BSRRL  = LCD_CS_PIN		// 片选拉高
#define 	LCD_CS_L     			LCD_CS_PORT->BSRRH  = LCD_CS_PIN		// 片选拉低

#define	LCD_DC_Command		   GPIO_ResetBits(LCD_DC_PORT, LCD_DC_PIN)	  		// 低电平，指令传输 
#define 	LCD_DC_Data		      GPIO_SetBits(LCD_DC_PORT, LCD_DC_PIN)				// 高电平，数据传输

#define 	LCD_Backlight_ON     GPIO_SetBits(LCD_Backlight_PORT,LCD_Backlight_PIN)		// 高电平，开启背光
#define 	LCD_Backlight_OFF  	GPIO_ResetBits(LCD_Backlight_PORT,LCD_Backlight_PIN)	// 低电平，关闭背光


#endif  // __LCD_SPI_154_H


