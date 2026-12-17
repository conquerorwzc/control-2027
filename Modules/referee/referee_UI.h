#ifndef REFEREE_UI_H
#define REFEREE_UI_H

#include "referee.h"

// 删除和刷新函数返回 1 表示已入队，0 表示参数不匹配、未收到本机 ID 或队列已满。
uint8_t UIDelete(referee_id_t *id, uint8_t operate, uint8_t layer);

void UILineDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x,
                uint32_t End_y);

void UIRectangleDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                     uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t End_x,
                     uint32_t End_y);

void UICircleDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                  uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y,
                  uint32_t Graph_Radius);

void UIOvalDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                uint32_t Graph_Color, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y, uint32_t end_x,
                uint32_t end_y);

void UIArcDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
               uint32_t Graph_Color, uint32_t Graph_StartAngle, uint32_t Graph_EndAngle, uint32_t Graph_Width,
               uint32_t Start_x, uint32_t Start_y, uint32_t end_x, uint32_t end_y);

void UIFloatDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                 uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Digit, uint32_t Graph_Width,
                 uint32_t Start_x, uint32_t Start_y, int32_t Graph_Float);

void UIIntDraw(Graph_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
               uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y,
               int32_t Graph_Integer);

void UICharDraw(String_Data_t *graph, char graphname[3], uint32_t Graph_Operate, uint32_t Graph_Layer,
                uint32_t Graph_Color, uint32_t Graph_Size, uint32_t Graph_Width, uint32_t Start_x, uint32_t Start_y,
                const char *fmt, ...);

// cnt 只支持 1、2、5、7，后面按值传入 cnt 个 Graph_Data_t。
uint8_t UIGraphRefresh(referee_id_t *id, int cnt, ...);

// 0x0301 / 0x0110，在本机选手端指定位置绘制文字，与其他交互消息共享 30 Hz。
// 向其他己方选手端发送文字通知时使用 RefereeSendText，单独限频 3 Hz。
uint8_t UICharRefresh(referee_id_t *id, String_Data_t text);

#endif
