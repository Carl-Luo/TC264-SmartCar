#include "key.h"
#include "zf_common_headfile.h"

#define PULLDOWN 0
#define PULLUP 1

#define Row1_High gpio_set_level(key8,1)
#define Row2_High gpio_set_level(key7,1)
#define Row3_High gpio_set_level(key6,1)
#define Row4_High gpio_set_level(key5,1)
#define Row1_Low  gpio_set_level(key8,0)
#define Row2_Low  gpio_set_level(key7,0)
#define Row3_Low  gpio_set_level(key6,0)
#define Row4_Low  gpio_set_level(key5,0)

#define Cross1    gpio_get_level(key4)
#define Cross2    gpio_get_level(key3)
#define Cross3    gpio_get_level(key2)
#define Cross4    gpio_get_level(key1)

#define Cross1_High gpio_set_level(key4,1)
#define Cross2_High gpio_set_level(key3,1)
#define Cross3_High gpio_set_level(key2,1)
#define Cross4_High gpio_set_level(key1,1)

#define Cross1_out gpio_set_dir(key4,GPO,GPO_PUSH_PULL)
#define Cross2_out gpio_set_dir(key3,GPO,GPO_PUSH_PULL)
#define Cross3_out gpio_set_dir(key2,GPO,GPO_PUSH_PULL)
#define Cross4_out gpio_set_dir(key1,GPO,GPO_PUSH_PULL)

#define Cross1_in gpio_set_dir(key4,GPI,GPO_PUSH_PULL)
#define Cross2_in gpio_set_dir(key3,GPI,GPO_PUSH_PULL)
#define Cross3_in gpio_set_dir(key2,GPI,GPO_PUSH_PULL)
#define Cross4_in gpio_set_dir(key1,GPI,GPO_PUSH_PULL)


Key_Type_e press_temp = Key_None;

void Key_Init(void)
{
    gpio_init(key8,GPO,1,PULLDOWN);
    gpio_init(key7,GPO,1,PULLDOWN);
    gpio_init(key6,GPO,1,PULLDOWN);
    gpio_init(key5,GPO,1,PULLDOWN);
    gpio_init(key4,GPI,1,PULLUP);
    gpio_init(key3,GPI,1,PULLUP);
    gpio_init(key2,GPI,1,PULLUP);
    gpio_init(key1,GPI,1,PULLUP);
}



/*
 * ¼üÅÌ
 * 1  2  3  A
 * 4  5  6  B
 * 7  8  9  C
 * X  0  J  D
 */

//°´¼ü¶ÁÈ¡
Key_Type_e Keyscan(void)
{
    press_temp = Key_None;

    Cross1_in;
    Cross2_in;
    Cross3_in;
    Cross4_in;

    Row1_Low;//ÐÐ
    Row2_High;
    Row3_High;
    Row4_High;

    if (Cross1 == 0)
        {press_temp = Number1;Cross1_out;Cross1_High;}
    if (Cross2 == 0)
        {press_temp = Number2;Cross2_out;Cross2_High;}
    if (Cross3 == 0)
        {press_temp = Number3;Cross3_out;Cross3_High;}
    if (Cross4 == 0)
        {press_temp = LetterA;Cross4_out;Cross4_High;}

    Row1_High;
    Row2_Low;
    Row3_High;
    Row4_High;

    if (Cross1 == 0)
        {press_temp = Number4;Cross1_out;Cross1_High;}
    if (Cross2 == 0)
        {press_temp = Number5;Cross2_out;Cross2_High;}
    if (Cross3 == 0)
        {press_temp = Number6;Cross3_out;Cross3_High;}
    if (Cross4 == 0)
        {press_temp = LetterB;Cross4_out;Cross4_High;}

    Row1_High;
    Row2_High;
    Row3_Low;
    Row4_High;

    if (Cross1 == 0)
        {press_temp = Number7;Cross1_out;Cross1_High;}
    if (Cross2 == 0)
        {press_temp = Number8;Cross2_out;Cross2_High;}
    if (Cross3 == 0)
        {press_temp = Number9;Cross3_out;Cross3_High;}
    if (Cross4 == 0)
        {press_temp = LetterC;  Cross4_out;Cross4_High;}

    Row1_High;
    Row2_High;
    Row3_High;
    Row4_Low;

    if (Cross1 == 0)
        {press_temp = Signx;Cross1_out;Cross1_High;}
    if (Cross2 == 0)
        {press_temp = Number0;Cross2_out;Cross2_High;}
    if (Cross3 == 0)
        {press_temp = Signj;Cross3_out;Cross3_High;}
    if (Cross4 == 0)
        {press_temp = LetterD;Cross4_out;Cross4_High;}

    Row1_High;
    Row2_High;
    Row3_High;
    Row4_High;

    return(press_temp);
}


