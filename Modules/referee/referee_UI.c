/**
 * @file referee_UI.C
 * @author kidneygood (you@domain.com)
 * @brief
 * @version 0.1
 * @date 2023-1-18
 *
 * @copyright Copyright (c) 2022
 *
 */
#include "referee_UI.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>

uint8_t UIDelete(referee_id_t *id, uint8_t operate, uint8_t layer)
{
    uint8_t data[UI_Operate_LEN_Del] = {operate, layer};
    return RefereeSendUI(id, UI_Data_ID_Del, data, sizeof(data));
}
/************************************************绘制直线*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Width    图形线宽
                Start_x、Start_y  起点xy坐标
                End_x、End_y   终点xy坐标
**********************************************************************************************************/

void UILineDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x,
                uint32_t End_y)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++) // 填充至‘0’为止
    {
        graph->graphic_name[2 - i] = graphname[i]; // 按内存地址增大方向填充，所以会有i与2-i
    }

    graph->operate_tpye = Graph_Operate;
    graph->graphic_tpye = UI_Graph_Line;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;

    graph->start_angle = 0;
    graph->end_angle = 0;
    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->radius = 0;
    graph->end_x = End_x;
    graph->end_y = End_y;
}

/************************************************绘制矩形*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Width    图形线宽
                Start_x、Start_y    起点xy坐标
                End_x、End_y        对角顶点xy坐标
**********************************************************************************************************/
void UIRectangleDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                     uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x,
                     uint32_t End_y)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->graphic_name[2 - i] = graphname[i];
    }

    graph->graphic_tpye = UI_Graph_Rectangle;
    graph->operate_tpye = Graph_Operate;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;

    graph->start_angle = 0;
    graph->end_angle = 0;
    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->radius = 0;
    graph->end_x = End_x;
    graph->end_y = End_y;
}

/************************************************绘制整圆*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Width    图形线宽
                Start_x、Start_y    圆心xy坐标
                Graph_Radius  圆形半径
**********************************************************************************************************/

void UICircleDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                  uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t Graph_Radius)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->graphic_name[2 - i] = graphname[i];
    }

    graph->graphic_tpye = UI_Graph_Circle;
    graph->operate_tpye = Graph_Operate;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;

    graph->start_angle = 0;
    graph->end_angle = 0;
    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->radius = Graph_Radius;
    graph->end_x = 0;
    graph->end_y = 0;
}
/************************************************绘制椭圆*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Width    图形线宽
                Start_x、Start_y    圆心xy坐标
                End_x、End_y        xy半轴长度
**********************************************************************************************************/
void UIOvalDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t end_x,
                uint32_t end_y)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->graphic_name[2 - i] = graphname[i];
    }

    graph->graphic_tpye = UI_Graph_Ellipse;
    graph->operate_tpye = Graph_Operate;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;
    graph->width = Graph_Width;

    graph->start_angle = 0;
    graph->end_angle = 0;
    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->radius = 0;
    graph->end_x = end_x;
    graph->end_y = end_y;
}

/************************************************绘制圆弧*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_StartAngle,Graph_EndAngle    起始终止角度
                Graph_Width    图形线宽
                Start_y,Start_y    圆心xy坐标
                x_Length,y_Length   xy半轴长度
**********************************************************************************************************/

void UIArcDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
               uint32_t Graph_Color, uint32_t Graph_StartAngle, uint32_t Graph_EndAngle, uint32_t Graph_Width,
               uint32_t Start_x, uint32_t Start_y, uint32_t end_x, uint32_t end_y)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->graphic_name[2 - i] = graphname[i];
    }

    graph->graphic_tpye = UI_Graph_Arc;
    graph->operate_tpye = Graph_Operate;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;

    graph->start_angle = Graph_StartAngle;
    graph->end_angle = Graph_EndAngle;
    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->radius = 0;
    graph->end_x = end_x;
    graph->end_y = end_y;
}

/************************************************绘制浮点型数据*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Size     字号
                Graph_Digit    小数位数
                Graph_Width    图形线宽
                Start_x、Start_y    开始坐标
                radius=a&0x3FF;   a为浮点数乘以1000后的32位整型数
                end_x=(a>>10)&0x7FF;
                end_y=(a>>21)&0x7FF;
**********************************************************************************************************/

void UIFloatDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                 uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Digit, uint32_t Graph_Width,
                 uint32_t Start_x, uint32_t Start_y, int32_t Graph_Float)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->graphic_name[2 - i] = graphname[i];
    }
    graph->graphic_tpye = UI_Graph_Float;
    graph->operate_tpye = Graph_Operate;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;

    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->start_angle = Graph_Size;
    graph->end_angle = Graph_Digit;

    graph->radius = Graph_Float & 0x3FF;
    graph->end_x = (Graph_Float >> 10) & 0x7FF;
    graph->end_y = (Graph_Float >> 21) & 0x7FF;
}

/************************************************绘制整型数据*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Size     字号
                Graph_Width    图形线宽
                Start_x、Start_y    开始坐标
                radius=a&0x3FF;   a为32位整型数
                end_x=(a>>10)&0x7FF;
                end_y=(a>>21)&0x7FF;
**********************************************************************************************************/
void UIIntDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
               uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y,
               int32_t Graph_Integer)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->graphic_name[2 - i] = graphname[i];
    }
    graph->graphic_tpye = UI_Graph_Int;
    graph->operate_tpye = Graph_Operate;
    graph->layer = Graph_Layer;
    graph->color = Graph_Color;

    graph->start_angle = Graph_Size;
    graph->end_angle = 0;
    graph->width = Graph_Width;
    graph->start_x = Start_x;
    graph->start_y = Start_y;
    graph->radius = Graph_Integer & 0x3FF;
    graph->end_x = (Graph_Integer >> 10) & 0x7FF;
    graph->end_y = (Graph_Integer >> 21) & 0x7FF;
}

/************************************************绘制字符型数据*************************************************
**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                graphname[3]   图片名称，用于标识更改
                Graph_Operate   图片操作，见头文件
                Graph_Layer    图层0-9
                Graph_Color    图形颜色
                Graph_Size     字号
                Graph_Width    图形线宽
                Start_x、Start_y    开始坐标

**参数：*graph Graph_Data类型变量指针，用于存放图形数据
                fmt需要显示的字符串
                此函数的实现和具体使用类似于printf函数
**********************************************************************************************************/
void UICharDraw(String_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y,
                const char *fmt, ...)
{
    int i;
    for (i = 0; i < 3 && graphname[i] != '\0'; i++)
    {
        graph->Graph_Control.graphic_name[2 - i] = graphname[i];
    }

    graph->Graph_Control.graphic_tpye = UI_Graph_Char;
    graph->Graph_Control.operate_tpye = Graph_Operate;
    graph->Graph_Control.layer = Graph_Layer;
    graph->Graph_Control.color = Graph_Color;

    graph->Graph_Control.width = Graph_Width;
    graph->Graph_Control.start_x = Start_x;
    graph->Graph_Control.start_y = Start_y;
    graph->Graph_Control.start_angle = Graph_Size;
    graph->Graph_Control.radius = 0;
    graph->Graph_Control.end_x = 0;
    graph->Graph_Control.end_y = 0;

    // 协议允许用满 30 字节，格式化需要的字符串结束符放在临时数组中。
    char text[sizeof(graph->show_Data) + 1] = {0};
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(text, sizeof(text), fmt, ap);
    va_end(ap);
    memcpy(graph->show_Data, text, sizeof(graph->show_Data));
    graph->Graph_Control.end_angle = strlen(text);
}

uint8_t UIGraphRefresh(referee_id_t *id, int cnt, ...)
{
    uint16_t sub_id;
    switch (cnt)
    {
    case 1:
        sub_id = UI_Data_ID_Draw1;
        break;
    case 2:
        sub_id = UI_Data_ID_Draw2;
        break;
    case 5:
        sub_id = UI_Data_ID_Draw5;
        break;
    case 7:
        sub_id = UI_Data_ID_Draw7;
        break;
    default:
        return 0; // 协议没有其他图形数量对应的子命令
    }

    Graph_Data_t graphs[7];
    va_list ap;
    va_start(ap, cnt);
    for (int i = 0; i < cnt; ++i)
        graphs[i] = va_arg(ap, Graph_Data_t);
    va_end(ap);

    return RefereeSendUI(id, sub_id, graphs, cnt * UI_Operate_LEN_PerDraw);
}

uint8_t UICharRefresh(referee_id_t *id, String_Data_t text)
{
    return RefereeSendUI(id, UI_Data_ID_DrawChar, &text, UI_Operate_LEN_DrawChar);
}
