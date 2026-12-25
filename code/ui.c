#include "zf_common_headfile.h"
#include "ui.h"

//页数声明
#define Page0_Item_Max  (sizeof(Page0_Item)/sizeof(Page0_Item[0])-1)
#define Page1_Item_Max  (sizeof(Page1_Item)/sizeof(Page1_Item[0])-1)
#define Page2_Item_Max  (sizeof(Page2_Item)/sizeof(Page2_Item[0])-1)
#define Page3_Item_Max  (sizeof(Page3_Item)/sizeof(Page3_Item[0])-1)
#define Page4_Item_Max  (sizeof(Page4_Item)/sizeof(Page4_Item[0])-1)




 int32_t W_S;//锟劫讹拷
 int32_t step_num;


//页数显示变量设置
Item_Lib const Page0_Item[] =
{
        "Kp_m",&kp_m,Float,RW,
        "Kd_m",&kd_m,Float,RW,
        "Error",&E,Float,RO,
        "soble_yu",&sobel_yu,Float,RW,
        "servo_Target",&servo_Target,Float,RW,
        "Target_L",&Target_L,Float,RW,
        "Target_R",&Target_R,Float,RW,
};
Item_Lib const Page1_Item[] =
{

        "Kp_motor_r",&right_closed_loop_Kp,Float,RW,
        "Ki_motor_r",&right_closed_loop_Ki,Float,RW,
        "Kd_motor_r",&right_closed_loop_Kd,Float,RW,
        "Kp_motor_l",&left_closed_loop_Kp,Float,RW,
        "Ki_motor_l",&left_closed_loop_Ki,Float,RW,
        "Kd_motor_l",&left_closed_loop_Kd,Float,RW,
        "threshold",&threshold,Float,RW,
};
Item_Lib const Page2_Item[] =
{


        "roll",&pitch,Float,RO,
        
        "CIRCLE_L",&CIRCLE_FLAG_L,Int32_t,RO,

        "CIRCLE_R",&CIRCLE_FLAG_R,Int32_t,RO,

        "BIZHANG_R",&BIZHANG_FLAG,Int32_t,RO,

        "podao",&ispo,Int32_t,RO,




};
Item_Lib const Page3_Item[] =
{
        "40",&a,Int32_t,RO,
        "50",&b,Int32_t,RO,
        "60",&c,Int32_t,RO,



};

//页数集合
Page_Lib const Page[] =
{
    {"data0", (Item_LibPtr)Page0_Item, Page0_Item_Max},
    {"data1", (Item_LibPtr)Page1_Item, Page1_Item_Max},
    {"data2", (Item_LibPtr)Page2_Item, Page2_Item_Max},
    {"data3", (Item_LibPtr)Page3_Item, Page3_Item_Max},

};

UI_CMD_e UI_CMD;

Key_Type_e Key_Detected;

Active_Type Active;

uint16_t const Page_MAX = (sizeof(Page) / sizeof(Page[0]) - 1);

//初始化
void UI_Init(void)
{
    Key_Init();
    //oled_init();
//        lcd_init();

//  eeprom_init();

    Active.ShowGraphic = FALSE;
    Active.Accuracy = 1;
    Active.PageNum = 0;
    Active.ItemNum = 0;
    Active.PagePtr = (Page_LibPtr) Page + Active.PageNum;
    Active.ItemPtr = (Active.PagePtr->ItemPtr + Active.ItemNum);
    Key_Detected = Key_None;
    UI_CMD = UI_None;
}

uint32_t Save_Addr;
int16_t Page_Num,Item_Num;

//void Save_Data(void)
//{
//  Storage_Erase(FLASH_USER_AREA0_User_ADDRESS,FLASH_USER_AREA0_User_SIZE);
//  Save_Addr = FLASH_USER_AREA0_User_ADDRESS;
//  for(Page_Num = 0;Page_Num <= Page_MAX;Page_Num++)
//  {
//      for(Item_Num = 0;Item_Num <= Page[Page_Num].Item_Max;Item_Num++)
//      {
//          if(Save_Addr > FLASH_USER_AREA0_User_ADDRESS+FLASH_USER_AREA0_User_SIZE){return;}
//          Storage_Write(Save_Addr,(Page[Page_Num].ItemPtr+Item_Num)->DataPtr,4);
//          Save_Addr+=4;
//      }
//  }
//}

uint32_t Read_Addr;

//void Read_Data(void)
//{
//  int16_t Page_Num,Item_Num;
//  Read_Addr = FLASH_USER_AREA0_User_ADDRESS;
//  for(Page_Num = 0;Page_Num <= Page_MAX;Page_Num++)
//  {
//      for(Item_Num = 0;Item_Num <= Page[Page_Num].Item_Max;Item_Num++)
//      {
//          if(Read_Addr > FLASH_USER_AREA0_User_ADDRESS+FLASH_USER_AREA0_User_SIZE){return;}
//          Storage_Read(Read_Addr,(Page[Page_Num].ItemPtr+Item_Num)->DataPtr,4);
//          Read_Addr+=4;
//      }
//  }
//}

//页数加
void Page_Plus(void)
{

    Active.ShowGraphic = FALSE;
    Active.PageNum++;
    if (Active.PageNum > Page_MAX)
        Active.PageNum = 0;
    Active.PagePtr = (Page_LibPtr) Page + Active.PageNum;
    Active.ItemNum = 0;
    Active.ItemPtr = Active.PagePtr->ItemPtr + Active.ItemNum;
}

//页数减
void Page_Minus(void)
{

    Active.ShowGraphic = FALSE;
    Active.PageNum--;
    if (Active.PageNum < 0)
        Active.PageNum = Page_MAX;
    Active.PagePtr = (Page_LibPtr) Page + Active.PageNum;
    Active.ItemNum = 0;
    Active.ItemPtr = Active.PagePtr->ItemPtr + Active.ItemNum;
}

//变量加算子
void Item_Plus(void)
{

    Active.ShowGraphic = FALSE;
    Active.ItemNum++;
    if (Active.ItemNum > Active.PagePtr->Item_Max)
        Active.ItemNum = 0;
    Active.ItemPtr = Active.PagePtr->ItemPtr + Active.ItemNum;
}

//变量减算子
void Item_Minus(void)
{

    Active.ShowGraphic = FALSE;
    Active.ItemNum--;
    if (Active.ItemNum < 0)
        Active.ItemNum = Active.PagePtr->Item_Max;
    Active.ItemPtr = Active.PagePtr->ItemPtr + Active.ItemNum;
}

//算子乘
void Accuracy_Plus(void)
{

    Active.Accuracy *= 10;
    if (Active.Accuracy > 1000)
        Active.Accuracy = 0.001;
}

//算子除
void Accuracy_Minus(void)
{

    Active.Accuracy /= 10;
    if (Active.Accuracy < 0.001)
        Active.Accuracy = 1000;
}

void Data_Plus(void)
{

    switch (Active.ItemPtr->Data_Attribute.Type) {
    case Double:
        *(double*) Active.ItemPtr->DataPtr += (double) Active.Accuracy;
        break;
    case Float:
        *(float*) Active.ItemPtr->DataPtr += (float) Active.Accuracy;
        break;
    case Int32_t:
        *(int32_t*) Active.ItemPtr->DataPtr += (int32_t) Active.Accuracy;
        break;
    case Uint32_t:
        *(uint32_t*) Active.ItemPtr->DataPtr += (uint32_t) Active.Accuracy;
        break;
    case Int16_t:
        *(int16_t*) Active.ItemPtr->DataPtr += (int16_t) Active.Accuracy;
        break;
    case Uint16_t:
        *(uint16_t*) Active.ItemPtr->DataPtr += (uint16_t) Active.Accuracy;
        break;
    case Int8_t:
        *(int8_t*) Active.ItemPtr->DataPtr += (int8_t) Active.Accuracy;
        break;
    case Uint8_t:
        *(uint8_t*) Active.ItemPtr->DataPtr += (uint8_t) Active.Accuracy;
        break;
    case Function:
        Active.ShowGraphic = TRUE;
        break;
    default:
        break;
    }
}

void Data_Minus(void)
{

    switch (Active.ItemPtr->Data_Attribute.Type) {
    case Double:
        *(double*) Active.ItemPtr->DataPtr -= (double) Active.Accuracy;
        break;
    case Float:
        *(float*) Active.ItemPtr->DataPtr -= (float) Active.Accuracy;
        break;
    case Int32_t:
        *(int32_t*) Active.ItemPtr->DataPtr -= (int32_t) Active.Accuracy;
        break;
    case Uint32_t:
        *(uint32_t*) Active.ItemPtr->DataPtr -= (uint32_t) Active.Accuracy;
        break;
    case Int16_t:
        *(int16_t*) Active.ItemPtr->DataPtr -= (int16_t) Active.Accuracy;
        break;
    case Uint16_t:
        *(uint16_t*) Active.ItemPtr->DataPtr -= (uint16_t) Active.Accuracy;
        break;
    case Int8_t:
        *(int8_t*) Active.ItemPtr->DataPtr -= (int8_t) Active.Accuracy;
        break;
    case Uint8_t:
        *(uint8_t*) Active.ItemPtr->DataPtr -= (uint8_t) Active.Accuracy;
        break;
    case Function:
        Active.ShowGraphic = FALSE;
        break;
    default:
        break;
    }
}

void UI_Process(void)
{

    switch (UI_CMD) {
    case UI_Value_Plus:
        Data_Plus();
//      Save_Data();
        break;
    case UI_Value_Minus:
        Data_Minus();
//      Save_Data();
        break;
    case UI_Page_Plus:
        Page_Plus();
        break;
    case UI_Page_Minus:
        Page_Minus();
        break;
    case UI_Item_Plus:
        Item_Plus();
        break;
    case UI_Item_Minus:
        Item_Minus();
        break;
    case UI_Accuracy_Plus:
        Accuracy_Plus();
        break;
    case UI_Accuracy_Minus:
        Accuracy_Minus();
        break;
    default:
        break;
    }
}


/******************************************
***********显示变量类型的位数设置*******************
 ******************************************/
void UI_ShowData(uint8 y,Item_LibPtr ItemPtr)
{
    tft180_show_string(10,y,ItemPtr->Name);
    switch (ItemPtr->Data_Attribute.Type) {
    case Float:
        tft180_show_float(80, y, (float) *(float*) ItemPtr->DataPtr,4,5);
        break;
    case Int32_t:
        tft180_show_int(80, y, (int32_t) *(int32_t*) ItemPtr->DataPtr,5);
        break;
    case Uint32_t:
        tft180_show_uint(80, y, (int32_t) *(int32_t*) ItemPtr->DataPtr,5);
        break;
    case Int16_t:
        tft180_show_int(80, y, (int32_t) *(int16_t*) ItemPtr->DataPtr,5);
        break;
    case Uint16_t:
        tft180_show_uint(80, y, (int32_t) *(uint16_t*) ItemPtr->DataPtr,5);
        break;
    }
}

//void UI_ShowData(uint8_t y, Item_LibPtr ItemPtr)
//{
//
//  lcd_showstr(y, 8, ItemPtr->Name);
//  switch (ItemPtr->Data_Attribute.Type) {
//  case Double:
//      Dis_Float(y, (float) *(double*) ItemPtr->DataPtr);
//      break;
//  case Float:
//      Dis_Float(y, (float) *(float*) ItemPtr->DataPtr);
//      break;
//  case Int32_t:
//      Dis_Int(y, (int32_t) *(int32_t*) ItemPtr->DataPtr);
//      break;
//  case Uint32_t:
//      Dis_Int(y, (int32_t) *(uint32_t*) ItemPtr->DataPtr);
//      break;
//  case Int16_t:
//      Dis_Int(y, (int32_t) *(int16_t*) ItemPtr->DataPtr);
//      break;
//  case Uint16_t:
//      Dis_Int(y, (int32_t) *(uint16_t*) ItemPtr->DataPtr);
//      break;
//  case Int8_t:
//      Dis_Int(y, (int32_t) *(int8_t*) ItemPtr->DataPtr);
//      break;
//  case Uint8_t:
//      Dis_Int(y, (int32_t) *(uint8_t*) ItemPtr->DataPtr);
//      break;
//  case Function:
//      lcd_showstr(y, 100, "Fun");
//  }
//}
int flag_show;
void UI_GetCmd(void)
{
    static Key_Type_e Key_Pressed_New = Key_None;
    static Key_Type_e Key_Pressed_Old = Key_None;

    Key_Pressed_New = Keyscan();

    if (Key_Pressed_New == Key_Pressed_Old)
    {
        UI_CMD = UI_None;
    }
    else
    {
        UI_CMD = (UI_CMD_e) Key_Pressed_New;
        Key_Pressed_Old = Key_Pressed_New;

    }
    if(UI_CMD==Number0&&flag_show!=1){flag_show=1;system_delay_ms(20);UI_CMD = Key_None;}
    if(UI_CMD==Number0&&flag_show==1){flag_show=0;tft180_clear();}
 //   tft180_show_int(35,0*16,UI_CMD,4);
}


/******************************************
显示函数，具体显示项目数需结合屏幕设置，此时字体设置为6*8大小，故为七栏
 ******************************************/
void UI_PutMsg(void)
{

    if(UI_CMD != UI_None)
        tft180_full(RGB565_WHITE);                              //锟斤拷锟斤拷

    tft180_show_string(0, 0, Active.PagePtr->Name);
    tft180_show_float(80,0,Active.Accuracy,4,5);
    if (Active.ShowGraphic == FALSE)
        {
        if (Active.ItemNum < 6)
                {
            tft180_show_string(0, (Active.ItemNum + 1)*16, ">");
            UI_ShowData( 1*16,Active.PagePtr->ItemPtr);
            if (Active.PagePtr->Item_Max<1)
                        {return;}
            UI_ShowData( 2*16,Active.PagePtr->ItemPtr + 1);
            if (Active.PagePtr->Item_Max<2)
                        {return;}
            UI_ShowData(3*16,Active.PagePtr->ItemPtr + 2);
                        if (Active.PagePtr->Item_Max<3)
                        {return;}
            UI_ShowData( 4*16,Active.PagePtr->ItemPtr + 3);
                        if (Active.PagePtr->Item_Max<4)
                        {return;}
            UI_ShowData( 5*16,Active.PagePtr->ItemPtr + 4);
                        if (Active.PagePtr->Item_Max<5)
                        {return;}
            UI_ShowData( 6*16,Active.PagePtr->ItemPtr + 5);
                        if (Active.PagePtr->Item_Max<6)
                        {return;}
            UI_ShowData( 7*16,Active.PagePtr->ItemPtr + 6);
//                        if (Active.PagePtr->Item_Max<7)
//                        {return;}
//            UI_ShowData( 7*16,Active.PagePtr->ItemPtr + 7);

        }
                else
                {
            tft180_show_string(3,1, ">");
//            UI_ShowData( 1*16,Active.ItemPtr - 7);
            UI_ShowData( 1*16,Active.ItemPtr - 6);
            UI_ShowData( 2*16,Active.ItemPtr - 5);
            UI_ShowData( 3*16,Active.ItemPtr - 4);
            UI_ShowData( 4*16,Active.ItemPtr - 3);
            UI_ShowData( 5*16,Active.ItemPtr - 2);
            UI_ShowData( 6*16,Active.ItemPtr - 1);
            UI_ShowData( 7*16,Active.ItemPtr);
        }
    }
        else
        {
        (*(tIsrFunc) Active.ItemPtr->DataPtr)();
    }
}

//void UI_SelectData(void)
//{
//
//  if(UI_CMD == UI_Save)
//  {
//      Save_Data();
//  }
//
//  if(UI_CMD== UI_Read)
//  {
//      Read_Data();
//  }
//}

/******************************************
总调用函数，可以放在循环中或是定时器中，刷新帧率不建议过高
 ******************************************/
void UI_Main(void)
{

    UI_GetCmd();
    if(flag_show)
    {
       // tft180_show_gray_image(0, 0, bin_image[0], MT9V03X_W, MT9V03X_H, MT9V03X_W, MT9V03X_H , 0);
        tft180_displayimage03x((const uint8 *)bin_image, MT9V03X_W, MT9V03X_H);
        for (int i = 0+2; i < image_h-1; i++)
        {

                 tft180_draw_point (ImageSide[i][0], i, uesr_BLUE);//显示起点 显示左边线
                 tft180_draw_point (ImageSide[i][1], i, uesr_GREEN);//显示起点 显示右边线
        }
    }
    else
    {

        UI_Process();
     //  UI_SelectData();
         UI_PutMsg();
    }

}


