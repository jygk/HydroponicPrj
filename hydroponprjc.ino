#include <LiquidCrystal.h>

#include <Wire.h>
#include <EEPROM.h>
#include <LiquidCrystal_I2C.h>
#include <iarduino_RTC.h>
#include "GyverEncoder.h"
#include <microDS18B20.h>
#include <BH1750.h>

#define INIT_ADDR 1023  // номер резервной ячейки (для EEPROM)
#define INIT_KEY 26     // ключ первого запуска. 0-254, на выбор (для EEPROM)

#define CLK 2  // Пины для подключения Encoder
#define DT 4
#define SW 3

#define PIN_RELAY 8  // Определяем пин, используемый для подключения реле

#define SENSOR A1    //pH meter Analog output to Arduino Analog Input 0
#define OFFSET 0.00  //deviation compensate
#define LED 13
#define SAMPLING_INTERVAL 20
#define PRINT_INTERVAL 800
#define ARRAY_LENGTH 20      //times of collection
int PH_ARRAY[ARRAY_LENGTH];  //Store the average value of the sensor feedback

Encoder enc(CLK, DT, SW);
LiquidCrystal_I2C lcd(0x27, 20, 4);
iarduino_RTC watch(RTC_DS3231);
MicroDS18B20<7> sensor;
BH1750 lightMeter;

constexpr auto pinSensor = A0;
constexpr auto pinSensorph = A1;
volatile int encCounter;
uint32_t timeBlink;          // Временная переменная для периода мигания курсора
bool visible = true;         // Переменная видимости курсора
bool homeChangeFlag = true;  // Флаги отрисовки экранов
bool mainMenuChangeFlag = false;
bool settings_RTC = false;
bool screen_4_Update = false;
bool screen_5_Update = false;
bool screen_6_Update = false;
bool screen_7_Update = false;
bool screen_8_Update = false;
bool screen_9_Update = false;
bool screen_10_Update = false;
bool startFlag = false;         //  Флаг при включении контроллера
bool openPump = true;           // Флаг для вкл/выкл
uint8_t screen = 1;             //  Текущий видимый экран
int cursorPosition = 0;         //  Текущая позиция курсора (отвечает за выбор активного пункта меню)
int8_t encSteps;                //  Текущее значение шагов энкодера
bool cursorMenuActive = false;  //  Флаг активности курсора (при горизонтальном перемещении стрелки в главном меню)
bool cursor_Meter_Reading_Active = false;
bool cursor_Pump_Active = false;

uint8_t hours, minutes, seconds;  // Время на главном экране
uint8_t days, months, years;      // Дата на главном экране
uint8_t old_s, old_h, old_D;      //  Предыдущее значение секунд, часов, дней
int warnings = 0;                 // Количество предупреждений
bool MinutesSecondsChangeFlag = true;
//////////////////////////////////////---РЕКОМЕНДУЕМОЕ ВРЕМЯ ОСВЕЩЕНИЯ РАСТЕНИЙ 16 ЧАСОВ В СУТКИ---
int8_t timeOn = 7;                      //  Время ВКЛючения освещения и подсветки дисплея
uint8_t timeOFF = 23;                   //  Время ВЫКЛючения освещения и подсветки дисплея (если установлен флаг выключать LCD на ночь)
#define timeLcdOn 60                    //  Время работы подсветки дисплея после активности, с
#define lcdOffFlag true                 //  Флаг выключения подсветки LCD на ночь: true если выключать ночью, false - если не выключать ночью
unsigned long previousMillis = 0;       // Время последнего срабатывания
unsigned long previousMillis_Pump = 0;  // Время последнего срабатывания для насоса
uint32_t timeOnBackLigth;

uint8_t grownPlantsDays = 30;  //  Необходимо дней для выращивания растения (согласно инструкции на упаковке)
uint8_t plantAge = 0;
uint8_t daysGrown = 0;
uint8_t activeField = 0;  // Текущее активное поле в настройках RTC (0-6)

bool DataChangeFlag = false;
bool HoursChangeFlag = false;


bool drainConditionUpdate = false;
bool humidityConditionUpdate = false;
bool pumpConditionUpdate = false;
bool valuePH_Update = false;
bool valueTDS_Update = false;
bool PH_Warning = false;
bool TDS_Warning = false;
bool valueIllumination_Update = false;
bool valueTemperature_Update = false;

int PH_ARRAY_INDEX = 0;
float Vn = 3.89;
float Ky = 3;
float Vstp = 0.05916;

unsigned long pumpOnDuration = 900000;    // 2 минуты (в миллисекундах) - 120000 - насос не работает 
unsigned long pumpOffDuration = 300000;  // 20 минут (в миллисекундах) - 1200000 - насос работает
unsigned long lastPumpChangeTime = 0;    // Время последнего изменения состояния насоса
bool pumpState = false;                  // Текущее состояние насоса (вкл/выкл)

//  Определяем системное время:                           //  Время загрузки скетча.
const char* strM = "JanFebMarAprMayJunJulAugSepOctNovDec";  //  Определяем массив всех вариантов текстового представления текущего месяца.
const char* sysT = __TIME__;                                //  Получаем время компиляции скетча в формате "SS:MM:HH".
const char* sysD = __DATE__;                                //  Получаем дату  компиляции скетча в формате "MMM:DD:YYYY", где МММ - текстовое представление текущего месяца, например: Jul.
//  Парсим полученные значения sysT и sysD в массив i:    //  Определяем массив «i» из 6 элементов типа int, содержащий следующие значения: секунды, минуты, часы, день, месяц и год компиляции скетча.
const int i[6]{ (sysT[6] - 48) * 10 + (sysT[7] - 48), (sysT[3] - 48) * 10 + (sysT[4] - 48), (sysT[0] - 48) * 10 + (sysT[1] - 48), (sysD[4] - 48) * 10 + (sysD[5] - 48), ((int)memmem(strM, 36, sysD, 3) + 3 - (int)&strM[0]) / 3, (sysD[9] - 48) * 10 + (sysD[10] - 48) };

void setup() {

  // Устанавливаем время компиляции скетча
  watch.begin();

  enc.setType(TYPE2);
  enc.setTickMode(AUTO);  //  Инициируем работу с энкодером

  watch.settime(i[0],i[1],i[2],i[3],i[4],i[5]);         // Устанавливаем время в модуль: i[0] сек, i[1] мин, i[2] час, i[3] день, i[4] месяц, i[5] год, без указания дня недели.

  Serial.begin(9600);
  lcd.init();       //  Инициируем работу с LCD дисплеем
  lcd.clear();      //  Очищаем дисплей
  lcd.backlight();  //  Включаем подсветку LCD дисплея

  lightMeter.begin();  // Для датчика освещённости

  pinMode(LED, OUTPUT);  //  Для PH-датчика

  // Достаём данные из памяти или обновляем их
  if (EEPROM.read(INIT_ADDR) != INIT_KEY) {  // первый запуск
    EEPROM.write(INIT_ADDR, INIT_KEY);       // записываем ключ
    eepromUpdate();
    Serial.println("Данные обновлены");
  } else {
    EEPROM.get(2, plantAge);
    EEPROM.get(3, grownPlantsDays);
    Serial.println("Данные считаны");
  }

  watch.gettime();   // Считываем текущее время из модуля.
  days = watch.day;  // Получаем текущий день месяца 1-31.
  old_D = days;

  pinMode(PIN_RELAY, OUTPUT);    // Объявляем пин реле как выход
  digitalWrite(PIN_RELAY, LOW);  // Выключаем реле - посылаем высокий сигнал
}

void eepromUpdate() {
  EEPROM.put(2, plantAge);
  EEPROM.put(3, grownPlantsDays);
}

void loop() {

  enc.tick();

  days = watch.day;
  months = watch.month;
  years = watch.year % 1000;
  hours = watch.Hours;
  minutes = watch.minutes;
  seconds = watch.seconds;

  // Если секунды превысили 59, корректируем минуты
  if (seconds >= 60) {
    seconds -= 60;
    minutes += 1;
    if (minutes >= 60) {
      minutes -= 60;
      hours += 1;
      if (hours >= 24) {
        hours -= 24;
        days += 1;
      }
    }
  }

  if (old_s != seconds) {

    MinutesSecondsChangeFlag = true;
    old_s = seconds;

    if (screen == 1 && lcdOffFlag && !((hours >= timeOn && hours < timeOFF) || (timeOn >= timeOFF && (hours > timeOn || hours < timeOFF))) && (timeOnBackLigth + timeLcdOn * 1000 < millis())) lcd.noBacklight();  //  условие выключения подсветки дисплея
    else lcd.backlight();

    if (old_h != hours) {
      HoursChangeFlag = true;
      old_h = hours;
    }                     //  Прошел час
    if (old_D != days) {  //  Прошел день
      DataChangeFlag = true;
      old_D = days;
      plantAge += 1;
      eepromUpdate();
    }
  }
  switch (screen) {  //  Вызов функций в зависимости от видимого экрана
    case 1:
      homeScreen();  //  Домашний экран
      break;
    case 2:
      mainMenu();  //  Главное меню
      break;
    case 3:
      settingsRTC();  // Настройки RTC датчика
      break;
    case 4:
      screen_4();  //  Меню: Значения PH/TDS и Освещение
      break;
    case 5:
      screen_5();  //  Рост и Дни
      break;
    // case 6:
    //   screen_6();  //  Слив
    //   break;
    case 7:
      screen_7();  //  Насос
      break;
    case 8:
      screen_8();  //  Значения PH/TDS
      break;
    case 9:
      screen_9();  //  Освещение
      break;
      // case 10:
      //   screen_10();  // Время досвета
      //   break;
  }

  unsigned long currentMillis = millis();

  // Проверяем, прошло ли 1000 миллисекунд
  if ((currentMillis - previousMillis >= 1000) and screen == 1) {
    ValuePH_Update();
    ValueTDS_Update();
    PH_TDS_Warnings();
    previousMillis = currentMillis;  // Обновляем время последнего срабатывания
    //Serial.println("it's 1 second");
    homeChangeFlag = true;
    Serial.println(watch.gettime("d-m-Y, H:i:s, D"));
  }

  unsigned long currentMillis_forPump = millis();

  if (pumpState) {
    if (currentMillis_forPump - lastPumpChangeTime >= pumpOnDuration) {
      openPump = false;
      if (screen == 7) {
        lcd.clear();
        screen_7_Update = true;
      } else {
        digitalWrite(PIN_RELAY, LOW);  // Отправляем сигнал на выключение реле
        Serial.println("Я где-то и насос вЫключен");
      }
      pumpState = false;                   // Выключаем насос
      lastPumpChangeTime = currentMillis;  // Обновляем время последнего изменения
      //Serial.println("Насос выключен");
    }
  } else {
    if (currentMillis_forPump - lastPumpChangeTime >= pumpOffDuration) {
      openPump = true;
      if (screen == 7) {
        lcd.clear();
        screen_7_Update = true;
      } else {
        digitalWrite(PIN_RELAY, HIGH);  // Отправляем сигнал на включение реле
        Serial.println("Я где-то и насос включен");
      }
      pumpState = true;                    // Выключаем насос
      lastPumpChangeTime = currentMillis;  // Обновляем время последнего изменения
      //Serial.println("Насос включен");
    }
  }

  if (enc.isPress()) {
    lcd.backlight();  //  Включаем подсветку экрана
    timeOnBackLigth = millis();
    if (screen == 1) {
      screen = 2;
      lcd.clear();         //  Очищаем экран
      cursorPosition = 0;  // Устанавливаем курсор в 0 (курсор - активный элемент на экране)

      // Активация курсора для главного меню
      cursorMenuActive = true;    // Курсор активен (можем прокручивать вверх и вниз - только для главного меню)
      mainMenuChangeFlag = true;  // Главное меню изменилось (требуется отрисовка на экране)

      return;
    }
    if (screen == 2) {
      cursorMenuActive = false;
      if (cursorPosition == 0) {
        screen = 4;
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        screen_4_Update = true;
        return;
      }
      if (cursorPosition == 1) {
        screen = 5;
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        screen_5_Update = true;
        return;
      }
      if (cursorPosition == 2) {
        screen = 7;
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        screen_7_Update = true;
        return;
      }
      if (cursorPosition == 3) {
        screen = 3;
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        settings_RTC = true;
        return;
      }
      if (cursorPosition == 4) {
        screen = 1;
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        homeChangeFlag = true;
      }
    }
    if (screen == 4) {
      if (cursorPosition == 0) {
        screen = 8;  // Экран со значениями PH/TDS
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        screen_8_Update = true;
        return;
      }
      if (cursorPosition == 1) {
        screen = 9;  // Экран со значениям освещённости и температуры
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        screen_9_Update = true;
        return;
      }
      if (cursorPosition == 2) {
        screen = 1;  // Экран со значениям освещённости и температуры
        lcd.clear();
        cursorPosition = 0;
        encSteps = 0;
        encCounter = 0;
        homeChangeFlag = true;
        return;
      }
    }
    if (screen == 5) {
      cursorPosition += 1;
      if (cursorPosition >= 2) {
        screen = 10;
        lcd.clear();
        cursorPosition = 0;
        screen_10_Update = true;
      }
      if (plantAge == 0) {
        // Если возраст растения 0, сбрасываем статистику
      }
    }
    if (screen == 6) {
      screen = 1;
      lcd.clear();
      cursorPosition = 0;
      homeChangeFlag = true;

      // По идее, если слив у нас будет зависеть от уровня воды в контейнере,
      // и открываться в тот момент, когда заполнится определённая часть,
      // то можно создать булевскую переменную condition_drain = false и менять её на true
      // в какой-нибудь момент кода и уже в отрисовке 6 экрана прописать
      // впрочем, там есть функция DrainConditionUpdate, обработать информацию можно там
      // if (condition_drain) {
      //   lcd.setCursor(1, 13);
      //   lcd.print("OPEN");
      // } else {
      //   lcd.setCursor(1, 13);
      //   lcd.print("CLOSE");
      // }

      return;
    }
    if (screen == 7) {
      if (cursorPosition == 1) {
        screen = 1;
        lcd.clear();
        cursorPosition = 0;
        homeChangeFlag = true;
        return;
      } else if (cursorPosition == 0) {
        if (openPump) {
          openPump = false;
        } else {
          openPump = true;
        }
        if (cursorPosition == 0) {
          lcd.clear();
          screen_7_Update = true;
          return;
        }
      }
    }
    if (screen == 8) {
      screen = 1;
      lcd.clear();
      cursorPosition = 0;
      homeChangeFlag = true;
      return;
    }
    if (screen == 9) {
      screen = 1;
      lcd.clear();
      cursorPosition = 0;
      homeChangeFlag = true;
      return;
    }
    if (screen == 10) {
      screen = 1;
      lcd.clear();
      cursorPosition = 0;
      homeChangeFlag = true;
      return;
    }
  }

  // IF PUSHED /////////////////////////////////////////////////////////////////////////////
  if (screen == 1) {
    lcd.backlight();
  }

  if ((screen == 2) && (enc.isTurn())) {
    encSteps = encCounter;  // Получаем число шагов энкодера
    if (encSteps < 0) {
      encCounter = 0;
    } else if (enc.isLeft() and encCounter != 0) {
      encCounter -= 1;
    } else if (enc.isRight()) {
      encCounter += 1;
    }
    cursorPosition = encCounter;
    if (cursorPosition >= 5) {
      encSteps = encSteps % 5;
      cursorPosition = encSteps;
    }
    if (cursorPosition >= 0 and cursorPosition < 5) {
      lcd.clear();
      mainMenuChangeFlag = true;
    }
    Serial.print("Открыто МЕНЮ и курсор на позиции: ");
    Serial.println(cursorPosition);
  }

  if ((screen == 4) && (enc.isTurn())) {
    Serial.print("4 screen's menu");
    encSteps = encCounter;  // Получаем число шагов энкодера
    if (encSteps < 0) {
      encCounter = 0;
    } else if (enc.isLeft() and encCounter != 0) {
      encCounter -= 1;
    } else if (enc.isRight()) {
      encCounter += 1;
    }
    cursorPosition = encCounter;
    if (cursorPosition >= 3) {
      encSteps = encSteps % 3;
      cursorPosition = encSteps;
    }
    if (cursorPosition >= 0 and cursorPosition < 3) {
      lcd.clear();
      screen_4_Update = true;
    }
    Serial.println(cursorPosition);
  }

  /////////////////////////////////////////////////////////////////////////////////////
  /* На третьем экране описана настройка RTC-датчика.
  По нажатию на энкодер осуществляется переход с одной части времени на другую, условно:
  часы -> минуты -> секунды -> день -> месяц -> год (*)
  При кручении энкодера изменяется само значение времени.
  
  Сначала опишем, что при нажатии будет меняться мигающая часть времени.
  То есть опищем переход (*)
  */

  if (screen == 3) {
    // Обработка нажатия энкодера: переключение между полями
    if (enc.isClick()) {
      activeField = (activeField + 1) % 6;  // Переключаемся между 0-6 (секунды -> минуты -> ... -> далее)
      lcd.clear();                          // Перерисовываем экран
      settings_RTC = true;
    }

    // Обработка прокрутки энкодера: изменение значений
    if (enc.isTurn()) {

      int8_t delta = 0;  // Направление вращения: -1 (влево), +1 (вправо)

      if (enc.isLeft()) {
        delta = -1;
      } else if (enc.isRight()) {
        delta = 1;
      }

      switch (activeField) {
        case 0:  // Секунды
          seconds += delta;
          Serial.println(seconds);
          if (seconds < 0) seconds = 59;
          if (seconds > 59) seconds = 0;
          watch.settime(seconds, -1, -1, -1, -1, -1);  // Обновляем только секунды
          break;
        case 1:  // Минуты
          minutes += delta;
          if (minutes < 0) minutes = 59;
          if (minutes > 59) minutes = 0;
          watch.settime(-1, minutes, -1, -1, -1, -1);  // Обновляем только минуты
          break;
        case 2:  // Часы
          hours += delta;
          if (hours < 0) hours = 23;
          if (hours > 23) hours = 0;
          watch.settime(-1, -1, hours, -1, -1, -1);  // Обновляем только часы
          break;
        case 3:  // День
          days += delta;
          if (days < 1) days = 31;
          if (days > 31) days = 1;
          watch.settime(-1, -1, -1, days, -1, -1);  // Обновляем только день
          break;
        case 4:  // Месяц
          months += delta;
          if (months < 1) months = 12;
          if (months > 12) months = 1;
          watch.settime(-1, -1, -1, -1, months, -1);  // Обновляем только месяц
          break;
        case 5:  // Год
          years += delta;
          if (years < 0) years = 99;
          if (years > 99) years = 0;
          watch.settime(-1, -1, -1, -1, -1, years);  // Обновляем только год
          break;
      }
    }
  }

    if ((screen == 3) && (enc.isHolded())) {
    Serial.print("После долгого нажатия энкодера произошло переключение с настроек RTC-датчика на главный экран");
    screen = 1;
    lcd.clear();
    cursorPosition = 0;
    encSteps = 0;
    encCounter = 0;
    homeChangeFlag = true;
  } 

  /////////////////////////////////////////////////////////////////////////////////////

  if ((screen == 7) && (enc.isTurn())) {
    Serial.print("7 screen's");
    encSteps = encCounter;  // Получаем число шагов энкодера
    if (encSteps < 0) {
      encCounter = 0;
    } else if (enc.isLeft() and encCounter != 0) {
      encCounter -= 1;
    } else if (enc.isRight()) {
      encCounter += 1;
    }
    cursorPosition = encCounter;
    if (cursorPosition >= 2) {
      encSteps = encSteps % 2;
      cursorPosition = encSteps;
    }
    if (cursorPosition >= 0 and cursorPosition < 2) {
      lcd.clear();
      screen_7_Update = true;
    }
    Serial.println(cursorPosition);
  }

  if (screen == 5) {
    Serial.println("It's 5 screen");
    encSteps = encCounter;
    Serial.print(encCounter);
    Serial.print(" - ");
    Serial.println(cursorPosition);
    if (cursorPosition == 1) {
      grownPlantsDays += encCounter;
      if (grownPlantsDays <= 1 || grownPlantsDays > 200) grownPlantsDays = 1;
      grownPlantUpdate();
      Serial.print("Курсор на позиции 1");
    }
    if (cursorPosition == 2) {
      plantAge += encCounter;
      if (plantAge <= 0 || plantAge > 200) plantAge = 0;
      if (plantAge > grownPlantsDays) plantAge = grownPlantsDays;
      plantAgeUpdate();
      Serial.print("Курсор на позиции 2");
    }
    if (cursorPosition == 3) {
      blinkSymbol(12, 3, 7, "FURTHER");
      Serial.print("Курсор на позиции 3");
    }
  }
}

void homeScreen() {
  if (homeChangeFlag) {  // Рисуем главный экран
    homeChangeFlag = false;
    lcd.setCursor(0, 0);
    lcd.print("  -  -    |   :  :  ");
    lcd.setCursor(0, 2);
    lcd.print("DAYS LEFT: ");
    lcd.setCursor(0, 3);
    lcd.print("WARNINGS: ");

    lcd.setCursor(15, 3);
    lcd.print(warnings);

    DataChangeFlag = true;
    HoursChangeFlag = true;
    MinutesSecondsChangeFlag = true;
  }

  if (DataChangeFlag) {  // Отображаем дату и кол-во предупреждений
    DataChangeFlag = false;
    days = watch.day;
    months = watch.month;
    years = watch.year % 1000;
    hours = watch.Hours;
    minutes = watch.minutes;
    seconds = watch.seconds + 14;

    // Если секунды превысили 59, корректируем минуты
    if (seconds >= 60) {
      seconds -= 60;
      minutes += 1;
      if (minutes >= 60) {
        minutes -= 60;
        hours += 1;
        if (hours >= 24) {
          hours -= 24;
          days += 1;
        }
      }
    }

    lcd.setCursor(0, 0);
    if (days < 10) {
      lcd.print("0");
      lcd.setCursor(1, 0);
      lcd.print(days);
    } else lcd.print(days);
    lcd.setCursor(3, 0);
    if (months < 10) {
      lcd.print("0");
      lcd.setCursor(4, 0);
      lcd.print(months);
    } else lcd.print(months);
    lcd.setCursor(6, 0);
    if (years < 10) {
      lcd.print("0");
      lcd.setCursor(7, 0);
      lcd.print(years);
    } else lcd.print(years);
    lcd.setCursor(15, 2);
    if (grownPlantsDays - plantAge < 0) lcd.print(0);
    else {
      lcd.setCursor(14, 2);
      daysGrown = grownPlantsDays - plantAge;
      lcd.print(daysGrown);
    }
  }
  if (HoursChangeFlag) {  // Отображаем часы
    HoursChangeFlag = false;
    lcd.setCursor(12, 0);
    if (hours < 10) {
      lcd.print("0");
      lcd.setCursor(13, 0);
      lcd.print(hours);
    } else lcd.print(hours);
  }
  if (MinutesSecondsChangeFlag) {  // Отображаем минуты и секунды
    MinutesSecondsChangeFlag = false;
    lcd.setCursor(15, 0);
    if (minutes < 10) {
      lcd.print("0");
      lcd.setCursor(16, 0);
      lcd.print(minutes);
    } else lcd.print(minutes);
    lcd.setCursor(18, 0);
    if (seconds < 10) {
      lcd.print("0");
      lcd.setCursor(19, 0);
      lcd.print(seconds);
    } else lcd.print(seconds);
  }
}

void mainMenu() {
  if (mainMenuChangeFlag) {
    mainMenuChangeFlag = false;
    lcd.setCursor(1, 0);
    lcd.print("SENSOR READINGS");
    lcd.setCursor(1, 1);
    lcd.print("PLANTING");
    lcd.setCursor(1, 2);
    lcd.print("PUMP");
    lcd.setCursor(1, 3);
    lcd.print("SETTINGS RTC");
    lcd.setCursor(16, 3);
    lcd.print("HOME");
  }
  if (cursorPosition == 4) {
    lcd.setCursor(15, 3);
    lcd.write(127);
  } else {
    lcd.setCursor(0, cursorPosition);
    lcd.write(126);
  }
}

///////////////////////////////////////////////SettingsRTC//////////////////////////
void settingsRTC() {
  if (settings_RTC) {
    settings_RTC = false;
    lcd.setCursor(1, 0);
    lcd.print("SETTING UP THE RTC");
    lcd.setCursor(6, 1);
    lcd.print("  :  :");
    lcd.setCursor(5, 2);
    lcd.print("  -  -20");
    lcd.setCursor(0, 3);
    lcd.print("LONG PRESS FOR HOME");
    lcd.write(126);
  }

  // Обновляем значения (с миганием активного поля)
  SecondsUpdate();  // Секунды
  MinutesUpdate();  // Минуты
  HoursUpdate();    // Часы
  DaysUpdate();     // День
  MonthsUpdate();   // Месяц
  YearsUpdate();    // Год

  // Мигание активного поля
  switch (activeField) {
    case 0: blinkSymbol(12, 1, 2, seconds < 10 ? "0" + String(seconds) : String(seconds)); break;
    case 1: blinkSymbol(9, 1, 2, minutes < 10 ? "0" + String(minutes) : String(minutes)); break;
    case 2: blinkSymbol(6, 1, 2, hours < 10 ? "0" + String(hours) : String(hours)); break;
    case 3: blinkSymbol(5, 2, 2, days < 10 ? "0" + String(days) : String(days)); break;
    case 4: blinkSymbol(8, 2, 2, months < 10 ? "0" + String(months) : String(months)); break;
    case 5: blinkSymbol(13, 2, 4, years < 10 ? "0" + String(years) : String(years)); break;
  }
}

void SecondsUpdate() {
    lcd.setCursor(12, 1);
    lcd.print("  ");
    lcd.setCursor(12, 1);
    if (seconds < 10) {
      lcd.print("0");
    }
    lcd.print(seconds);
}

void MinutesUpdate() {
    lcd.setCursor(9, 1);
    lcd.print("  ");
    lcd.setCursor(9, 1);
    if (minutes < 10) {
      lcd.print("0");
    }
    lcd.print(minutes);
}

void HoursUpdate() {
    lcd.setCursor(6, 1);
    lcd.print("  ");
    lcd.setCursor(6, 1);
    if (hours < 10) {
      lcd.print("0");
    }
    lcd.print(hours);
}

void DaysUpdate() {
    lcd.setCursor(5, 2);
    lcd.print("  ");
    lcd.setCursor(5, 2);
    if (days < 10) {
      lcd.print("0");
    }
    lcd.print(days);
}

void MonthsUpdate() {
    lcd.setCursor(8, 2);
    lcd.print("  ");
    lcd.setCursor(8, 2);
    if (months < 10) {
      lcd.print("0");
    }
    lcd.print(months);
}

void YearsUpdate() {
    lcd.setCursor(13, 2);
    lcd.print("  ");
    lcd.setCursor(13, 2);
    if (years < 10) {
      lcd.print("0");
    }
    lcd.print(years);
}
///////////////////////////////МЕНЮ: Значения PH/TDS и освещённость////////////////////////////
void screen_4() {
  if (screen_4_Update) {
    screen_4_Update = false;
    Serial.print("4 screen is working....");
    lcd.setCursor(1, 0);
    lcd.print("VALUES PH/TDS");
    lcd.setCursor(1, 1);
    lcd.print("ILLUM./TEMPERAT.");
    lcd.setCursor(12, 3);
    lcd.print("FURTHER");
    //lcd.write(126);
  }
  if (cursorPosition < 2) {
    lcd.setCursor(0, cursorPosition);
    lcd.write(126);
  } else {
    lcd.setCursor(19, cursorPosition + 1);
    lcd.write(126);
  }
}
///////////////////////////////////////////Рост и дни////////////////////////////////
void screen_5() {
  if (screen_5_Update) {
    screen_5_Update = false;
    lcd.setCursor(4, 0);
    lcd.write(45);
    lcd.print("GROWTH, DAYS");
    lcd.write(45);
    lcd.setCursor(0, 1);
    lcd.print("TOTAL: ");
    lcd.setCursor(0, 2);
    lcd.print("CURRENT: ");
    lcd.setCursor(12, 3);
    lcd.print("FURTHER");
    lcd.write(126);
  }
  grownPlantUpdate();
  plantAgeUpdate();
}
void grownPlantUpdate() {
  if (cursorPosition == 1) blinkSymbol(10, 1, 3, String(grownPlantsDays));
  else {
    lcd.setCursor(10, 1);
    lcd.print("   ");
    lcd.setCursor(10, 1);
    lcd.print(grownPlantsDays);
  }
}
void plantAgeUpdate() {
  if (cursorPosition == 2) blinkSymbol(10, 2, 3, String(plantAge));
  else {
    lcd.setCursor(10, 2);
    lcd.print("   ");
    lcd.setCursor(10, 2);
    lcd.print(plantAge);
  }
}
///////////////////////////////////////////////СЛИВ////////////////////////////
// void screen_6() {
//   // (x,y)
//   if (screen_6_Update) {
//     screen_6_Update = false;
//     lcd.setCursor(5, 0);
//     lcd.print("DRAIN");
//     lcd.setCursor(0, 1);
//     lcd.print("CONDITION: ");
//     lcd.setCursor(0, 2);
//     lcd.print("HUMIDITY: ");
//     lcd.setCursor(15, 3);
//     lcd.print("DONE");
//     lcd.write(126);
//     HumidityConditionUpdate();
//   }
//   DrainConditionUpdate();
// }
// void DrainConditionUpdate() {  // Состояние слива: открыт/закрыт
//   if (drainConditionUpdate) {
//   }
// }
// void HumidityConditionUpdate() {  // Значение влажности
//   if (humidityConditionUpdate) {
//   }
// }

///////////////////////////////////////////////НАСОС///////////////////////////////
void screen_7() {
  if (screen_7_Update) {
    screen_7_Update = false;
    lcd.setCursor(7, 0);
    lcd.print("PUMP");
    lcd.setCursor(0, 2);
    lcd.print("CONDITION: ");
    //lcd.write(126);
    lcd.setCursor(15, 3);
    lcd.print("DONE");
    //lcd.write(126);
    if (cursorPosition == 0) {
      lcd.setCursor(11, 2);
      lcd.write(126);
    } else if (cursorPosition == 1) {
      lcd.setCursor(19, 3);
      lcd.write(126);
    }

    if (openPump == false) {
      lcd.setCursor(12, 2);
      lcd.print("ON");
      digitalWrite(PIN_RELAY, HIGH);
      Serial.println("Я на экране 'PUMP' и насос ВКЛЮЧЕН");
    } else {
      lcd.setCursor(12, 2);
      lcd.print("OFF");
      digitalWrite(PIN_RELAY, LOW);
      Serial.println("Я на экране 'PUMP' и насос ВЫКЛЮЧЕН");
    }
  }
}

////////////////////////////////////////// Значения PH/TDS /////////////////////////////////
void screen_8() {
  if (screen_8_Update) {
    screen_8_Update = false;
    // (x,y)
    lcd.setCursor(3, 0);
    lcd.print("VALUES PH/TDS");
    lcd.setCursor(0, 1);
    lcd.print("PH: ");
    lcd.setCursor(0, 2);
    lcd.print("TDS: ");
    lcd.setCursor(15, 3);
    lcd.print("DONE");
    lcd.write(126);
  }
  ValuePH_Update();
  ValueTDS_Update();
  PH_TDS_Warnings();
}
void ValuePH_Update() {
  valuePH_Update = true;
  if (valuePH_Update) {
    valuePH_Update = false;
    static unsigned long SAMPLING_TIME = millis();
    static unsigned long PRINT_TIME = millis();
    static float VOLTAGE;
    if (millis() - SAMPLING_TIME > SAMPLING_INTERVAL) {
      PH_ARRAY[PH_ARRAY_INDEX++] = analogRead(SENSOR);
      if (PH_ARRAY_INDEX == ARRAY_LENGTH) PH_ARRAY_INDEX = 0;
      VOLTAGE = AVERAGE_ARRAY(PH_ARRAY, ARRAY_LENGTH) * 5.0 / 1024;
      SAMPLING_TIME = millis();
    }
    if (millis() - PRINT_TIME > PRINT_INTERVAL)  //Every 800 milliseconds, print a numerical, convert the state of the LED indicator
    {
      //Serial.print("VOLATGE OUTPUT: ");
      //Serial.println(VOLTAGE, 2);
      digitalWrite(LED, digitalRead(LED) ^ 1);
      float pH = (VOLTAGE) * (-7.9444) + 38.5572;
      PRINT_TIME = millis();

      // Проверяем PH воды на уровень качества
      // Для листового салата: 6.0 - 7.0
      if (pH < 6.0 or pH > 8.0) {
        PH_Warning = true;
      } else {
        PH_Warning = false;
      }

      if (screen != 1) {
        if (pH >= 100) {
          lcd.setCursor(5, 1);
          lcd.print(pH);
        } else {
          lcd.setCursor(5, 1);
          lcd.print('0');
          lcd.setCursor(6, 1);
          lcd.print(pH);
        }
      }
    }
  }
}
double AVERAGE_ARRAY(int* ARR, int NUMBER) {
  int i;
  int max, min;
  double AVG;
  long AMOUNT = 0;
  if (NUMBER <= 0) {
    Serial.println("ERROR!/n");
    return 0;
  }
  if (NUMBER < 5) {  //less than 5, calculated directly statistics
    for (i = 0; i < NUMBER; i++) {
      AMOUNT += ARR[i];
    }
    AVG = AMOUNT / NUMBER;
    return AVG;
  } else {
    if (ARR[0] < ARR[1]) {
      min = ARR[0];
      max = ARR[1];
    } else {
      min = ARR[1];
      max = ARR[0];
    }
    for (i = 2; i < NUMBER; i++) {
      if (ARR[i] < min) {
        AMOUNT += min;  //arr<min
        min = ARR[i];
      } else {
        if (ARR[i] > max) {
          AMOUNT += max;  //arr>max
          max = AMOUNT += ARR[i];
        } else {
          AMOUNT += ARR[i];  //min<=arr<=max
        }
      }  //if
    }    //for
    AVG = (double)AMOUNT / (NUMBER - 2);
  }  //if
  return AVG;
}
void ValueTDS_Update() {
  valueTDS_Update = true;

  if (valueTDS_Update and screen == 1) {
    valueTDS_Update = false;
    // считываем данные с датчика влажности почвы
    int valueSensor = analogRead(pinSensor);
    // переводим данные с датчика в напряжение
    float voltageSensor = valueSensor * 5 / 1024.0;
    // конвертируем напряжение в концентрацию
    float tdsSensor = (133.42 * pow(voltageSensor, 3) - 255.86 * pow(voltageSensor, 2) + 857.39 * voltageSensor) * 0.5;

    // Проверяем ppm воды на уровень качества:
    // для салата оптимальное значение 560 - 840 частиц на миллион
    if (tdsSensor < 560 or tdsSensor > 840) {
      TDS_Warning = true;
    } else {
      TDS_Warning = false;
    }
  } else if (valueTDS_Update) {
    valueTDS_Update = false;
    // считываем данные с датчика влажности почвы
    int valueSensor = analogRead(pinSensor);
    // переводим данные с датчика в напряжение
    float voltageSensor = valueSensor * 5 / 1024.0;
    // конвертируем напряжение в концентрацию
    float tdsSensor = (133.42 * pow(voltageSensor, 3) - 255.86 * pow(voltageSensor, 2) + 857.39 * voltageSensor) * 0.5;

    // Проверяем ppm воды на уровень качества:
    // для салата оптимальное значение 560 - 840 частиц на миллион
    if (tdsSensor < 560 or tdsSensor > 840) {
      TDS_Warning = true;
    } else {
      TDS_Warning = false;
    }

    if (tdsSensor >= 100) {
      lcd.setCursor(5, 2);
      lcd.print(tdsSensor);
    } else {
      lcd.setCursor(5, 2);
      lcd.print('0');
      lcd.setCursor(6, 2);
      lcd.print(tdsSensor);
    }
    lcd.print(" ppm");
  }
}
void PH_TDS_Warnings() {
  if (TDS_Warning or PH_Warning) {
    if (TDS_Warning and PH_Warning) {
      warnings = 2;
    } else {
      warnings = 1;
    }
    TDS_Warning = false;
    PH_Warning = false;
  }
}

///////////////////////////////Значения освещённости и температуры///////////////////
void screen_9() {
  if (screen_9_Update) {
    screen_9_Update = false;
    lcd.setCursor(1, 0);
    lcd.print("ILLUMINATION: ");
    lcd.setCursor(1, 1);
    lcd.print("TEMPERATURE: ");
    lcd.setCursor(15, 3);
    lcd.print("DONE");
    lcd.write(126);
  }
  ValueIllumination_Update();
  ValueTemperature_Update();
}
void ValueIllumination_Update() {
  valueIllumination_Update = true;
  if (valueIllumination_Update) {
    valueIllumination_Update = false;
    uint16_t lux = lightMeter.readLightLevel();
    if (lux >= 100) {
      lcd.setCursor(14, 0);
      lcd.print(lux);
    } else {
      lcd.setCursor(14, 0);
      lcd.print('0');
      lcd.setCursor(15, 0);
      lcd.print(lux);
    }
    //delay(500);
  } else Serial.println("error with Illumination!");
}
void ValueTemperature_Update() {
  valueTemperature_Update = true;
  if (valueTemperature_Update) {
    valueTemperature_Update = false;
    // запрос температуры
    sensor.requestTemp();
    // вместо delay используй таймер на millis(), пример async_read
    // проверяем успешность чтения и выводим
    if (sensor.readTemp()) {
      //Serial.println(sensor.getTemp());
      lcd.setCursor(14, 1);
      double temp = sensor.getTemp();
      lcd.print(temp);
      //delay(500);
    } else Serial.println("error with Temperature!");
  }
}

/////////////////////////////////Время досвета////////////////////////////////////////
void screen_10() {
  if (screen_10_Update) {
    screen_10_Update = false;
    lcd.setCursor(1, 0);
    lcd.write(45);
    lcd.print("THE TIME OF LIGHT");
    lcd.write(45);
    lcd.setCursor(5, 1);
    lcd.print(":00 -   :00");
    lcd.setCursor(12, 3);
    lcd.print("FURTHER");
    lcd.write(126);
  }
  timeLightOnUpdate();
  timeLightOffUpdate();
}

void timeLightOnUpdate() {
  if (cursorPosition == 1) blinkSymbol(3, 1, 2, timeOn < 10 ? String("0" + String(timeOn)) : String(timeOn));
  else {
    lcd.setCursor(3, 1);
    lcd.print("  ");
    lcd.setCursor(3, 1);
    if (timeOn < 10) lcd.print("0");
    lcd.print(timeOn);
  }
}
void timeLightOffUpdate() {
  if (cursorPosition == 2) blinkSymbol(11, 1, 2, timeOFF < 10 ? String("0" + String(timeOFF)) : String(timeOFF));
  else {
    lcd.setCursor(11, 1);
    lcd.print("  ");
    lcd.setCursor(11, 1);
    if (timeOFF < 10) lcd.print("0");
    lcd.print(timeOFF);
  }
}
////////////////////////////////////////////////////////////////////////////
// МИГАНИЕ СИМВОЛОВ, ОКОЛО КОТОРЫХ НАХОДИТСЯ КУРСОР
// uint8_t x - координата столбца на дисплее, где начинается мигание.
// uint8_t y — координата строки на дисплее, где начинается мигание.
// uint8_t maxLength — максимальная длина текста, который будет мигать.
// String text — текст, который будет мигать.
void blinkSymbol(uint8_t x, uint8_t y, uint8_t maxLength, String text) {  //  Функция мигания курсором
  if (timeBlink + 500 < millis()) {                                       // Меняем состояние каждые 500мс
    timeBlink = millis();
    visible = !visible;
  }
  if (visible) {
    for (uint8_t i = 0; i < text.length(); i++) {
      lcd.setCursor(x + i, y);
      lcd.print(text[i]);
    }
  } else {
    for (uint8_t i = 0; i < maxLength; i++) {
      lcd.setCursor(x + i, y);
      lcd.write(254);
    }
  }
}
