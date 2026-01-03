#ifndef __TRACK_H
#define __TRACK_H

// 仅做声明（extern），不定义变量！

extern float xun;         // 循迹加权值（定义在Track.c中）

void xunji_Init(void);
void xunji_Update(void);
void xunji_PrintData(void);

#endif
