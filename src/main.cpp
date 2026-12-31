// ZoneFit | ESP32-WROOM-32 + FreeRTOS
// ControlTask 管理選單與運動狀態，其他任務透過 Queue 交換資料。
#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <MAX30105.h>
#include <Preferences.h>
#include <esp_timer.h>
#include <algorithm>
#include <cmath>
#include <stdarg.h>
#include <atomic>

// ── 1. GPIO 腳位設定 ──

// MAX30102
#define MAX_SDA     21
#define MAX_SCL     22

// OLED SH1106
#define OLED_SDA    23
#define OLED_SCL    26

// 旋轉編碼器
#define ENC_CLK     32
#define ENC_DT      33
#define ENC_SW      25

// 震動馬達
#define MOTOR_PIN   27

// RGB LED
#define RED_PIN     16
#define GREEN_PIN   17
#define BLUE_PIN    18

// RGB PWM 通道
#define RED_CH      0
#define GREEN_CH    1
#define BLUE_CH     2

#define PWM_FREQ    5000
#define PWM_RES     8

// ── 2. 系統參數 ──

const float HYSTERESIS = 3.0f;

const uint32_t ZONE_DELAY = 5000;
const uint32_t ALERT_INTERVAL = 15000;

const uint32_t OLED_INTERVAL = 200;
const uint32_t DEBUG_INTERVAL = 1000;
const uint32_t RTOS_INTERVAL = 5000;

const uint32_t FINGER_THRESHOLD = 50000;

// RGB 最大亮度，範圍 0~255
const uint8_t ZONEFIT_LED_BRIGHTNESS = 180;

// 除錯訊息
const bool DEBUG_ENCODER = false;
const bool DEBUG_CONTROL = false;
const bool DEBUG_DISPLAY = false;
const bool DEBUG_RGB = true;

// ── 3. 硬體物件 ──

MAX30105 sensor;

// 保留原本正常的軟體 I2C
U8G2_SH1106_128X64_NONAME_F_SW_I2C oled(
    U8G2_R0,
    OLED_SCL,
    OLED_SDA,
    U8X8_PIN_NONE
);

Preferences prefs;

// ── 4. FreeRTOS Queue ──

QueueHandle_t events;
QueueHandle_t readings;
QueueHandle_t motorQueue;
QueueHandle_t displayQueue;
QueueHandle_t rgbQueue;

// ── 5. Task Handle ──

TaskHandle_t sensorHandle = nullptr;
TaskHandle_t inputHandle = nullptr;
TaskHandle_t vibrationHandle = nullptr;
TaskHandle_t controlHandle = nullptr;
TaskHandle_t displayHandle = nullptr;
TaskHandle_t rgbHandle = nullptr;

// ── 6. RTOS 效能監測 ──

std::atomic<uint32_t> sensorCount{0};
std::atomic<uint32_t> sampleCount{0};
std::atomic<uint32_t> inputCount{0};
std::atomic<uint32_t> vibrationCount{0};
std::atomic<uint32_t> displayCount{0};
std::atomic<uint32_t> rgbCount{0};

std::atomic<uint32_t> displayTimeUs{0};
std::atomic<uint32_t> displayMaxUs{0};

std::atomic<uint32_t> encoderEvents{0};
std::atomic<uint32_t> droppedEvents{0};

std::atomic<bool> motorActive{false};

uint32_t controlCount = 0;
uint32_t controlMaxPeriodUs = 0;

// ── 7. 系統時間 ──

uint64_t msNow()
{
    return esp_timer_get_time() / 1000ULL;
}

// ── 8. 使用者設定 ──

struct Config
{
    int age = 22;
    int zone = 2;
    int minutes = 30;
    int down = 0;
};

// ==================================================
// 9. 運動紀錄
// 保留原本的 NVS 資料結構
// ==================================================

struct Record
{
    uint32_t id = 0;
    uint32_t seconds = 0;

    uint32_t n = 0;
    uint32_t sum = 0;
    uint32_t peak = 0;
    uint32_t hit = 0;

    Config cfg;
};

struct Store
{
    uint32_t version = 1;
    uint32_t count = 0;

    Config cfg;

    Record rows[5];

    void push(Record r)
    {
        r.id = rows[0].id + 1;

        for (int i = 4; i > 0; i--)
        {
            rows[i] = rows[i - 1];
        }

        rows[0] = r;

        if (count < 5)
        {
            count++;
        }
    }
};

Store db;

bool storageOK = false;
bool saved = true;

// ── 10. NVS 儲存 ──

bool persist()
{
    saved = storageOK &&
        prefs.putBytes(
            "data",
            &db,
            sizeof(db)
        ) == sizeof(db);

    if (saved)
    {
        Serial.println("NVS Save Success");
    }
    else
    {
        Serial.println("NVS Save Failed");
    }

    return saved;
}

// ── 11. NVS 讀取 ──

void loadData()
{
    storageOK = prefs.begin(
        "zonefit",
        false
    );

    saved = storageOK;

    if (!storageOK)
    {
        Serial.println("NVS Init Failed");
        return;
    }

    if (prefs.isKey("data"))
    {
        Store temp;

        if (
            prefs.getBytesLength("data")
                == sizeof(temp) &&

            prefs.getBytes(
                "data",
                &temp,
                sizeof(temp)
            ) == sizeof(temp) &&

            temp.version == 1 &&
            temp.count <= 5 &&

            temp.cfg.age >= 10 &&
            temp.cfg.age <= 90 &&

            temp.cfg.zone >= 1 &&
            temp.cfg.zone <= 5 &&

            temp.cfg.minutes >= 1 &&
            temp.cfg.minutes <= 120 &&

            (temp.cfg.down == 0 ||
             temp.cfg.down == 1)
        )
        {
            db = temp;

            Serial.println("NVS Load Success");
        }
        else
        {
            saved = false;

            Serial.println("NVS Data Error");
        }
    }
}

// ── 12. 心率 Zone 計算 ──

int zoneOf(float bpm, int age)
{
    if (bpm <= 0)
    {
        return -1;
    }

    float maxHR = 220 - age;

    float percentage =
        bpm / maxHR * 100.0f;

    if (percentage < 50) return 0;
    if (percentage < 60) return 1;
    if (percentage < 70) return 2;
    if (percentage < 80) return 3;
    if (percentage < 90) return 4;

    return 5;
}

// ── 13. Zone 遲滯判斷 ──

int stableZone = -1;

int getStableZone(float bpm, int age)
{
    if (bpm <= 0)
    {
        stableZone = -1;

        return -1;
    }

    float maxHR = 220 - age;

    if (stableZone == -1)
    {
        stableZone = zoneOf(bpm, age);

        return stableZone;
    }

    // 向上切換
    while (stableZone < 5)
    {
        float upper =
            maxHR *
            (50 + stableZone * 10)
            / 100.0f;

        if (bpm >= upper + HYSTERESIS)
        {
            stableZone++;
        }
        else
        {
            break;
        }
    }

    // 向下切換
    while (stableZone > 0)
    {
        float lower =
            maxHR *
            (40 + stableZone * 10)
            / 100.0f;

        if (bpm <= lower - HYSTERESIS)
        {
            stableZone--;
        }
        else
        {
            break;
        }
    }

    return stableZone;
}

// ── 14. 運動計時器 ──

struct TimerState
{
    uint64_t base = 0;
    uint64_t start = 0;

    bool running = false;

    Record rec;

    uint64_t elapsed(uint64_t t) const
    {
        return base +
            (running ? t - start : 0);
    }

    uint64_t limit() const
    {
        return rec.cfg.minutes * 60000ULL;
    }

    bool due(uint64_t t) const
    {
        return rec.cfg.down &&
               elapsed(t) >= limit();
    }

    uint32_t shown(uint64_t t) const
    {
        if (!rec.cfg.down)
        {
            return elapsed(t) / 1000;
        }

        if (due(t))
        {
            return 0;
        }

        return
            (limit() - elapsed(t) + 999)
            / 1000;
    }

    void toggle(uint64_t t)
    {
        if (running)
        {
            base = elapsed(t);
        }
        else
        {
            start = t;
        }

        running = !running;
    }

    void add(float bpm, int zone)
    {
        if (
            !running ||
            bpm <= 0 ||
            zone < 0
        )
        {
            return;
        }

        uint32_t value = lroundf(bpm);

        rec.n++;
        rec.sum += value;

        if (value > rec.peak)
        {
            rec.peak = value;
        }

        if (zone == rec.cfg.zone)
        {
            rec.hit++;
        }
    }
};

TimerState workout;

// ── 15. 心率訊號處理演算法 ──

struct Pulse
{
    bool finger = false;
    bool armed = false;
    bool tracking = false;

    float dc = 0;

    float buf[5] = {};

    float sum = 0;
    float env = 0;
    float peak = 0;

    int idx = 0;

    int n = 0;
    int pos = 0;

    int rr[5] = {};

    int candidate = 0;
    int streak = 0;

    uint32_t s = 0;
    uint32_t last = 0;
    uint32_t valid = 0;
    uint32_t top = 0;

    // 心跳間隔中位數

    float median() const
    {
        int a[5] = {};

        for (int i = 0; i < n; i++)
        {
            a[i] = rr[i];
        }

        std::sort(a, a + n);

        if (n == 0)
        {
            return 0;
        }

        return
            (a[n / 2] +
             a[(n - 1) / 2]) * 0.5f;
    }

    // 清除心率資料

    void clearRate()
    {
        n = 0;
        pos = 0;

        streak = 0;
        candidate = 0;

        last = 0;
        valid = 0;
    }

    // 心跳偵測

    void beat()
    {
        if (!last)
        {
            last = top;
            return;
        }

        uint32_t d = top - last;

        if (d < 27)
        {
            return;
        }

        last = top;

        if (d > 171)
        {
            clearRate();

            last = top;

            return;
        }

        // 異常值判斷

        if (
            n >= 3 &&
            fabsf(float(d) - median())
                > 0.30f * median()
        )
        {
            if (
                streak &&
                fabsf(float(d) - candidate)
                    < candidate * 0.15f
            )
            {
                streak++;
            }
            else
            {
                streak = 1;
            }

            candidate = d;

            if (streak < 3)
            {
                return;
            }

            clearRate();

            last = top;
        }

        streak = 0;

        rr[pos] = d;

        pos = (pos + 1) % 5;

        if (n < 5)
        {
            n++;
        }

        valid = s;
    }

    // IR 原始訊號處理

    void feed(long ir)
    {
        if (ir < FINGER_THRESHOLD)
        {
            if (finger)
            {
                *this = Pulse();
            }

            return;
        }

        if (!finger)
        {
            finger = true;
            dc = ir;
        }

        s++;

        // DC 基線估計

        dc = 0.95f * dc
           + 0.05f * ir;

        // 五點移動平均

        sum -= buf[idx];

        buf[idx] = dc - ir;

        sum += buf[idx];

        idx = (idx + 1) % 5;

        float x =
            sum / (s < 5 ? s : 5);

        // 動態門檻

        env = fmaxf(
            x,
            env * 0.995f
        );

        float th = fmaxf(
            20,
            0.4f * env
        );

        // 等待訊號穩定

        if (s < 200)
        {
            return;
        }

        if (!tracking &&
            x < th * 0.25f)
        {
            armed = true;
        }

        if (armed && x > th)
        {
            tracking = true;
            armed = false;

            peak = x;
            top = s;
        }

        // 峰值偵測

        if (tracking)
        {
            if (x > peak)
            {
                peak = x;
                top = s;
            }

            if (x < peak * 0.5f)
            {
                tracking = false;

                beat();
            }
        }

        // 超過三秒未偵測有效心跳

        if (
            valid &&
            s - valid > 300
        )
        {
            clearRate();
        }
    }
};

// ── 16. 心率資料結構 ──

struct Reading
{
    uint64_t time;

    float bpm;
    float fs;

    int n;

    bool finger;
};

Reading hr = {};

// ==================================================
// 17. SensorTask
// Core 0 / Priority 4
// ==================================================

void SensorTask(void *parameter)
{
    Pulse p;

    uint32_t samples = 0;

    uint64_t from = msNow();

    float hz = 0;

    TickType_t tick =
        xTaskGetTickCount();

    Serial.printf(
        "SensorTask started on Core %d\n",
        xPortGetCoreID()
    );

    for (;;)
    {
        sensorCount++;

        sensor.check();

        while (sensor.available())
        {
            long ir =
                sensor.getFIFOIR();

            p.feed(ir);

            sensor.nextSample();

            uint64_t t = msNow();

            samples++;
            sampleCount++;

            if (t - from >= 1000)
            {
                hz =
                    samples * 1000.0f
                    / (t - from);

                samples = 0;

                from = t;
            }

            float bpm = 0;

            if (p.n == 5)
            {
                bpm =
                    6000.0f / p.median();
            }

            Reading r = {
                t,
                bpm,
                hz,
                p.n,
                p.finger
            };

            xQueueOverwrite(
                readings,
                &r
            );
        }

        vTaskDelayUntil(
            &tick,
            pdMS_TO_TICKS(5)
        );
    }
}

// ── 18. 旋轉編碼器事件 ──

enum Action
{
    LEFT_STEP,
    RIGHT_STEP,
    CLICK,
    HOLD
};

int readEncoderPins()
{
    return
        (digitalRead(ENC_CLK) << 1)
        | digitalRead(ENC_DT);
}

const char *actionName(Action a)
{
    switch (a)
    {
        case LEFT_STEP:
            return "LEFT";

        case RIGHT_STEP:
            return "RIGHT";

        case CLICK:
            return "CLICK";

        case HOLD:
            return "HOLD";

        default:
            return "UNKNOWN";
    }
}

void sendKey(Action a)
{
    encoderEvents++;

    if (
        xQueueSend(
            events,
            &a,
            0
        ) != pdTRUE
    )
    {
        droppedEvents++;

        Serial.println(
            "[ERROR] Encoder Queue Full"
        );
    }

    if (DEBUG_ENCODER)
    {
        Serial.printf(
            "[ENCODER] %s\n",
            actionName(a)
        );
    }
}

// ==================================================
// 19. InputTask
// Core 1 / Priority 4
// ==================================================

void InputTask(void *parameter)
{
    const int8_t lut[] = {
         0, -1,  1,  0,
         1,  0,  0, -1,
        -1,  0,  0,  1,
         0,  1, -1,  0
    };

    int prev = readEncoderPins();

    int steps = 0;

    int raw = HIGH;
    int stable = HIGH;

    uint32_t change = 0;
    uint32_t pressed = 0;

    Serial.printf(
        "InputTask started on Core %d\n",
        xPortGetCoreID()
    );

    for (;;)
    {
        inputCount++;

        uint32_t now = millis();

        int b = digitalRead(ENC_SW);

        int state = readEncoderPins();

        // 防彈跳

        if (b != raw)
        {
            raw = b;
            change = now;
        }

        if (
            raw != stable &&
            now - change >= 30
        )
        {
            stable = raw;

            if (!stable)
            {
                pressed = now;
            }
            else
            {
                if (now - pressed >= 1500)
                {
                    sendKey(HOLD);
                }
                else
                {
                    sendKey(CLICK);
                }
            }
        }

        // 判斷旋轉方向

        if (!stable || !raw)
        {
            steps = 0;
        }
        else
        {
            steps += lut[
                (prev << 2) | state
            ];

            if (steps >= 4)
            {
                sendKey(RIGHT_STEP);
                steps = 0;
            }

            if (steps <= -4)
            {
                sendKey(LEFT_STEP);
                steps = 0;
            }
        }

        prev = state;

        vTaskDelay(1);
    }
}

// ── 20. 震動模式 ──

enum Buzz
{
    B_IDLE,
    B_STOP,
    B_ONE,
    B_TWO,
    B_HIGH,
    B_DONE
};

void buzz(Buzz b)
{
    if (b != B_IDLE)
    {
        xQueueOverwrite(
            motorQueue,
            &b
        );
    }
}

// ==================================================
// 21. VibrationTask
// Core 1 / Priority 2
// ==================================================

void VibrationTask(void *parameter)
{
    Buzz b = B_STOP;

    Serial.printf(
        "VibrationTask started on Core %d\n",
        xPortGetCoreID()
    );

    for (;;)
    {
        if (
            b == B_STOP ||
            b == B_IDLE
        )
        {
            xQueueReceive(
                motorQueue,
                &b,
                portMAX_DELAY
            );

            continue;
        }

        vibrationCount++;

        int count = 2;
        int duration = 180;

        switch (b)
        {
            case B_ONE:
                count = 1;
                duration = 180;
                break;

            case B_TWO:
                count = 2;
                duration = 180;
                break;

            case B_HIGH:
                count = 2;
                duration = 500;
                break;

            case B_DONE:
                count = 3;
                duration = 500;
                break;

            default:
                break;
        }

        Serial.printf(
            "[%lu ms] Motor: %d x %d ms\n",
            millis(),
            count,
            duration
        );

        Buzz next = B_STOP;

        for (int i = 0; i < count; i++)
        {
            motorActive = true;

            digitalWrite(
                MOTOR_PIN,
                HIGH
            );

            bool changed =
                xQueueReceive(
                    motorQueue,
                    &next,
                    pdMS_TO_TICKS(duration)
                ) == pdTRUE;

            digitalWrite(
                MOTOR_PIN,
                LOW
            );

            motorActive = false;

            if (changed)
            {
                break;
            }

            if (i + 1 < count)
            {
                if (
                    xQueueReceive(
                        motorQueue,
                        &next,
                        pdMS_TO_TICKS(200)
                    ) == pdTRUE
                )
                {
                    break;
                }
            }
        }

        b = next;
    }
}

// ── 22. Zone 偏離提醒 ──

struct ZoneAlert
{
    int side = 0;

    bool warned = false;
    bool sent = false;

    uint64_t since = 0;
    uint64_t previous = 0;

    Buzz poll(
        uint64_t t,
        bool valid,
        int delta
    )
    {
        if (!valid)
        {
            bool cancel = warned;

            side = 0;
            warned = false;

            return cancel ?
                B_STOP : B_IDLE;
        }

        int dir = 0;

        if (delta > 0)
        {
            dir = 1;
        }
        else if (delta < 0)
        {
            dir = -1;
        }

        if (dir != side)
        {
            side = dir;
            since = t;
        }

        // 回到目標區間

        if (dir == 0)
        {
            if (!warned)
            {
                return B_IDLE;
            }

            if (t - since < 1000)
            {
                return B_IDLE;
            }

            warned = false;

            Serial.printf(
                "[%lu ms] Back to target\n",
                millis()
            );

            return B_ONE;
        }

        // 持續偏離五秒

        if (t - since < ZONE_DELAY)
        {
            return B_IDLE;
        }

        // 提醒間隔十五秒

        if (
            sent &&
            t - previous < ALERT_INTERVAL
        )
        {
            return B_IDLE;
        }

        previous = t;

        sent = true;
        warned = true;

        if (dir < 0)
        {
            Serial.printf(
                "[%lu ms] Zone LOW\n",
                millis()
            );

            return B_TWO;
        }

        Serial.printf(
            "[%lu ms] Zone HIGH\n",
            millis()
        );

        return B_HIGH;
    }
};

ZoneAlert alertState;

// ── 23. OLED 選單頁面 ──

enum Page
{
    HOME,
    QUICK,
    EXERCISE,
    SETTINGS,
    HISTORY,
    RESULT
};

Page page = HOME;

int item = 0;
int row = 0;
int hist = 0;

bool edit = false;
bool started = false;

uint64_t nextLog = 0;

// ── 24. RGB LED 顏色結構 ──

struct RGBColor
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

// Zone 0~5 對應顏色

const RGBColor zoneColors[6] =
{
    {255, 255, 255},  // Zone 0 白色
    {0,   0,   255},  // Zone 1 藍色
    {0,   255, 0},    // Zone 2 綠色
    {255, 255, 0},    // Zone 3 黃色
    {255, 70,  0},    // Zone 4 橘色
    {255, 0,   0}     // Zone 5 紅色
};

const RGBColor COLOR_OFF =
    {0, 0, 0};

const RGBColor COLOR_WHITE =
    {255, 255, 255};

const RGBColor COLOR_PURPLE =
    {150, 0, 255};

const RGBColor COLOR_GREEN =
    {0, 255, 0};

// ── 25. RGB LED PWM 控制 ──

void setRGB(
    uint8_t r,
    uint8_t g,
    uint8_t b
)
{
    ledcWrite(RED_CH, r);
    ledcWrite(GREEN_CH, g);
    ledcWrite(BLUE_CH, b);
}

void showColor(
    RGBColor color,
    uint8_t brightness
)
{
    uint8_t r =
        uint16_t(color.r) *
        brightness / 255;

    uint8_t g =
        uint16_t(color.g) *
        brightness / 255;

    uint8_t b =
        uint16_t(color.b) *
        brightness / 255;
    setRGB(r, g, b);
}

void initRGB()
{
    ledcSetup(
        RED_CH,
        PWM_FREQ,
        PWM_RES
    );

    ledcSetup(
        GREEN_CH,
        PWM_FREQ,
        PWM_RES
    );

    ledcSetup(
        BLUE_CH,
        PWM_FREQ,
        PWM_RES
    );

    ledcAttachPin(
        RED_PIN,
        RED_CH
    );

    ledcAttachPin(
        GREEN_PIN,
        GREEN_CH
    );

    ledcAttachPin(
        BLUE_PIN,
        BLUE_CH
    );
    setRGB(0, 0, 0);
}

// ── 26. RGB 燈光模式 ──

enum RGBMode
{
    RGB_OFF_MODE,
    RGB_MEASURING,
    RGB_STEADY,
    RGB_LOW_ZONE,
    RGB_HIGH_ZONE,
    RGB_PAUSED,
    RGB_FINISHED
};

struct RGBData
{
    RGBMode mode;

    int zone;
};

// ── 27. RGB 狀態判斷 ──

void updateRGBState()
{
    static int lastMode = -1;
    static int lastZone = -100;

    RGBData data;

    data.mode = RGB_OFF_MODE;
    data.zone = -1;

    // 快速心率量測模式

    if (page == QUICK)
    {
        if (!hr.finger || !hr.time)
        {
            data.mode = RGB_OFF_MODE;
        }
        else if (
            hr.n < 5 ||
            stableZone < 0
        )
        {
            data.mode = RGB_MEASURING;
        }
        else
        {
            data.mode = RGB_STEADY;
            data.zone = stableZone;
        }
    }

    // 運動模式

    else if (page == EXERCISE)
    {
        if (
            started &&
            !workout.running
        )
        {
            data.mode = RGB_PAUSED;
        }
        else if (
            !hr.finger ||
            !hr.time
        )
        {
            data.mode = RGB_OFF_MODE;
        }
        else if (
            hr.n < 5 ||
            stableZone < 0
        )
        {
            data.mode = RGB_MEASURING;
        }
        else
        {
            data.zone = stableZone;

            if (!started)
            {
                data.mode = RGB_STEADY;
            }
            else if (
                stableZone < db.cfg.zone
            )
            {
                data.mode = RGB_LOW_ZONE;
            }
            else if (
                stableZone > db.cfg.zone
            )
            {
                data.mode = RGB_HIGH_ZONE;
            }
            else
            {
                data.mode = RGB_STEADY;
            }
        }
    }

    // 運動結束

    else if (page == RESULT)
    {
        data.mode = RGB_FINISHED;
    }

    // 只有模式改變才傳送 Queue

    if (
        int(data.mode) != lastMode ||
        data.zone != lastZone
    )
    {
        xQueueOverwrite(
            rgbQueue,
            &data
        );

        lastMode = int(data.mode);
        lastZone = data.zone;

        if (DEBUG_RGB)
        {
            Serial.printf(
                "[RGB] Mode:%d | Zone:%d\n",
                int(data.mode),
                data.zone
            );
        }
    }
}

// ==================================================
// 28. RGBTask
// Core 0 / Priority 2
// ==================================================

void RGBTask(void *parameter)
{
    Serial.printf(
        "RGBTask started on Core %d\n",
        xPortGetCoreID()
    );

    RGBData current;

    current.mode = RGB_OFF_MODE;
    current.zone = -1;

    uint32_t modeStart = millis();

    for (;;)
    {
        RGBData incoming;

        // 非阻塞接收最新 RGB 指令

        if (
            xQueueReceive(
                rgbQueue,
                &incoming,
                0
            ) == pdTRUE
        )
        {
            current = incoming;

            modeStart = millis();
        }

        rgbCount++;

        uint32_t elapsed =
            millis() - modeStart;

        RGBColor color = COLOR_OFF;

        uint8_t brightness = 0;

        if (
            current.zone >= 0 &&
            current.zone <= 5
        )
        {
            color =
                zoneColors[current.zone];
        }

        switch (current.mode)
        {
            // 熄滅
            case RGB_OFF_MODE:
            {
                brightness = 0;
                break;
            }

            // 白色呼吸燈
            case RGB_MEASURING:
            {
                color = COLOR_WHITE;

                float phase =
                    (elapsed % 2000)
                    / 2000.0f;

                float level =
                    0.5f -
                    0.5f * cosf(
                        6.2831853f * phase
                    );

                brightness =
                    uint8_t(
                        level * ZONEFIT_LED_BRIGHTNESS
                    );

                break;
            }

            // Zone 顏色恆亮
            case RGB_STEADY:
            {
                brightness =
                    ZONEFIT_LED_BRIGHTNESS;

                break;
            }

            // 低於目標，慢閃
            // 亮 500 ms、滅 500 ms

            case RGB_LOW_ZONE:
            {
                brightness =
                    (elapsed % 1000 < 500)
                    ? ZONEFIT_LED_BRIGHTNESS : 0;

                break;
            }

            // 高於目標，快閃
            // 亮 200 ms、滅 200 ms

            case RGB_HIGH_ZONE:
            {
                brightness =
                    (elapsed % 400 < 200)
                    ? ZONEFIT_LED_BRIGHTNESS : 0;

                break;
            }

            // 暫停，紫色呼吸燈

            case RGB_PAUSED:
            {
                color = COLOR_PURPLE;

                float phase =
                    (elapsed % 2500)
                    / 2500.0f;

                float level =
                    0.5f -
                    0.5f * cosf(
                        6.2831853f * phase
                    );

                brightness =
                    uint8_t(
                        level * ZONEFIT_LED_BRIGHTNESS
                    );

                break;
            }

            // 運動結束，綠色閃三次

            case RGB_FINISHED:
            {
                color = COLOR_GREEN;

                if (elapsed < 1800)
                {
                    brightness =
                        (elapsed % 600 < 300)
                        ? ZONEFIT_LED_BRIGHTNESS : 0;
                }
                else
                {
                    brightness = 0;
                }

                break;
            }

            default:
            {
                brightness = 0;
                break;
            }
        }

        showColor(
            color,
            brightness
        );

        // 每 20 ms 更新一次 PWM 亮度
        vTaskDelay(
            pdMS_TO_TICKS(20)
        );
    }
}

// ── 29. OLED Queue 資料結構 ──

struct DisplayData
{
    Page page;

    Reading hr;

    Config cfg;

    Record record;

    int stableZone;

    int item;
    int row;
    int hist;

    uint32_t recordCount;

    bool edit;
    bool started;
    bool saved;
    bool running;

    uint32_t seconds;
};

// ── 30. 傳送 OLED 顯示資料 ──

void sendDisplayData(uint64_t t)
{
    DisplayData data = {};

    data.page = page;

    data.hr = hr;

    data.cfg = db.cfg;

    if (
        db.count > 0 &&
        hist >= 0 &&
        hist < int(db.count)
    )
    {
        data.record = db.rows[hist];
    }

    data.stableZone = stableZone;

    data.item = item;
    data.row = row;
    data.hist = hist;

    data.recordCount = db.count;

    data.edit = edit;
    data.started = started;
    data.saved = saved;

    data.running = workout.running;

    data.seconds = workout.shown(t);

    xQueueOverwrite(
        displayQueue,
        &data
    );
}

// ── 31. 結束運動 ──

void finishWorkout(uint64_t t)
{
    alertState = ZoneAlert();

    uint64_t elapsedTime =
        workout.elapsed(t);

    if (workout.due(t))
    {
        buzz(B_DONE);

        workout.rec.seconds =
            workout.limit() / 1000;

        Serial.printf(
            "[%lu ms] Countdown completed\n",
            millis()
        );

        Serial.printf(
            "Countdown error: %llu ms\n",
            (unsigned long long)(
                elapsedTime - workout.limit()
            )
        );
    }
    else
    {
        buzz(B_STOP);

        workout.rec.seconds =
            elapsedTime / 1000;
    }

    workout.base = elapsedTime;
    workout.running = false;

    db.push(workout.rec);

    persist();

    page = RESULT;

    started = false;
    hist = 0;

    Serial.printf(
        "[%lu ms] Workout Finished\n",
        millis()
    );
}

// ── 32. 選單事件處理 ──

void handle(Action a, uint64_t t)
{
    int d = 0;

    if (a == RIGHT_STEP)
    {
        d = 1;
    }

    if (a == LEFT_STEP)
    {
        d = -1;
    }

    // 運動模式

    if (page == EXERCISE)
    {
        if (a == HOLD)
        {
            if (started)
            {
                finishWorkout(t);
            }
            else
            {
                page = HOME;
            }
        }

        if (a == CLICK)
        {
            started = true;

            workout.toggle(t);

            alertState = ZoneAlert();

            if (workout.running)
            {
                buzz(B_ONE);

                Serial.printf(
                    "[%lu ms] Workout Start/Resume\n",
                    millis()
                );
            }
            else
            {
                buzz(B_TWO);

                Serial.printf(
                    "[%lu ms] Workout Pause\n",
                    millis()
                );
            }

            nextLog =
                workout.base / 1000 + 1;
        }

        return;
    }

    // 長按返回

    if (a == HOLD)
    {
        if (edit)
        {
            edit = false;

            persist();
        }
        else
        {
            page = HOME;
        }

        return;
    }

    switch (page)
    {
        case HOME:
        {
            item =
                (item + d + 4) % 4;

            if (a == CLICK)
            {
                const Page pages[] = {
                    QUICK,
                    EXERCISE,
                    SETTINGS,
                    HISTORY
                };

                page = pages[item];

                row = 0;
                hist = 0;

                workout = TimerState();

                workout.rec.cfg = db.cfg;

                started = false;

                alertState = ZoneAlert();
            }

            break;
        }

        case SETTINGS:
        {
            if (a == CLICK)
            {
                edit = !edit;

                if (!edit)
                {
                    persist();
                }
            }
            else if (!edit)
            {
                row =
                    (row + d + 4) % 4;
            }
            else
            {
                Config &c = db.cfg;

                if (row == 0)
                {
                    c.age = constrain(
                        c.age + d,
                        10,
                        90
                    );

                    stableZone = -1;
                }

                if (row == 1)
                {
                    c.zone = constrain(
                        c.zone + d,
                        1,
                        5
                    );
                }

                if (row == 2)
                {
                    c.down = !c.down;
                }

                if (row == 3)
                {
                    c.minutes = constrain(
                        c.minutes + d,
                        1,
                        120
                    );
                }
            }

            break;
        }

        case HISTORY:
        {
            if (db.count)
            {
                hist =
                    (hist + d + int(db.count))
                    % int(db.count);
            }

            if (a == CLICK)
            {
                page = HOME;
            }

            break;
        }

        default:
        {
            if (a == CLICK)
            {
                page = HOME;
            }

            break;
        }
    }
}

// ── 33. OLED 基本繪圖函式 ──

void textAt(
    int x,
    int y,
    const char *fmt,
    ...
)
{
    char buf[64];

    va_list args;
    va_start(args, fmt);

    vsnprintf(
        buf,
        sizeof(buf),
        fmt,
        args
    );

    va_end(args);
    oled.drawStr(x, y, buf);
}

void centerText(
    int y,
    const char *fmt,
    ...
)
{
    char buf[64];

    va_list args;
    va_start(args, fmt);

    vsnprintf(
        buf,
        sizeof(buf),
        fmt,
        args
    );

    va_end(args);

    int width =
        oled.getStrWidth(buf);

    int x = (128 - width) / 2;

    if (x < 0)
    {
        x = 0;
    }
    oled.drawStr(x, y, buf);
}

void drawHeader(const char *title)
{
    oled.setFont(
        u8g2_font_6x12_tf
    );
    centerText(10, "%s", title);

    oled.drawHLine(
        0,
        13,
        128
    );
}

void drawMenuItem(
    int y,
    const char *label,
    bool selected
)
{
    oled.setFont(
        u8g2_font_6x12_tf
    );

    if (selected)
    {
        oled.drawBox(
            0,
            y,
            128,
            12
        );

        oled.setDrawColor(0);
    }

    oled.drawStr(
        4,
        y + 10,
        label
    );

    oled.setDrawColor(1);
}

void drawProgress(
    int x,
    int y,
    int w,
    int h,
    float percentage
)
{
    percentage = constrain(
        percentage,
        0.0f,
        100.0f
    );

    oled.drawFrame(
        x,
        y,
        w,
        h
    );

    int fillWidth =
        (w - 2) * percentage / 100.0f;

    if (fillWidth > 0)
    {
        oled.drawBox(
            x + 1,
            y + 1,
            fillWidth,
            h - 2
        );
    }
}

void drawHeart(int x, int y)
{
    oled.drawDisc(
        x + 4,
        y + 4,
        4
    );

    oled.drawDisc(
        x + 12,
        y + 4,
        4
    );

    oled.drawTriangle(
        x,
        y + 5,
        x + 16,
        y + 5,
        x + 8,
        y + 15
    );
}

// ── 34. OLED 主選單 ──

void drawHome(const DisplayData &d)
{
    if (d.saved)
    {
        drawHeader("ZONEFIT");
    }
    else
    {
        drawHeader("NVS ERROR");
    }

    const char *menu[] = {
        "Quick HR",
        "Workout",
        "Settings",
        "History"
    };

    for (int i = 0; i < 4; i++)
    {
        drawMenuItem(
            15 + i * 12,
            menu[i],
            i == d.item
        );
    }
}

// ── 35. OLED 快速心率量測 ──

void drawQuick(const DisplayData &d)
{
    drawHeader("HEART RATE");

    oled.setFont(
        u8g2_font_6x12_tf
    );

    if (!d.hr.time)
    {
        centerText(
            36,
            "Sensor offline"
        );

        return;
    }

    if (!d.hr.finger)
    {
        drawHeart(56, 20);

        centerText(
            51,
            "Place Finger"
        );

        return;
    }

    if (
        d.hr.n < 5 ||
        d.stableZone < 0
    )
    {
        centerText(
            30,
            "Measuring..."
        );

        centerText(
            44,
            "%d / 5",
            d.hr.n
        );

        drawProgress(
            10,
            51,
            108,
            8,
            d.hr.n * 20.0f
        );

        return;
    }
    drawHeart(5, 22);

    oled.setFont(
        u8g2_font_helvB18_tf
    );

    textAt(
        29,
        40,
        "%.0f",
        d.hr.bpm
    );

    oled.setFont(
        u8g2_font_6x12_tf
    );
    textAt(91, 38, "BPM");

    float percentage =
        d.hr.bpm * 100.0f /
        (220 - d.cfg.age);

    textAt(
        2,
        53,
        "ZONE %d",
        d.stableZone
    );

    textAt(
        83,
        53,
        "%.1f%%",
        percentage
    );

    drawProgress(
        1,
        56,
        126,
        7,
        percentage
    );
}

// ── 36. OLED 運動畫面 ──

void drawWorkout(const DisplayData &d)
{
    oled.setFont(
        u8g2_font_6x12_tf
    );

    const char *state;

    if (!d.started)
    {
        state = "READY";
    }
    else if (d.running)
    {
        state = "RUN";
    }
    else
    {
        state = "PAUSE";
    }

    textAt(
        0,
        10,
        "%s",
        d.cfg.down ?
        "COUNTDOWN" :
        "COUNT UP"
    );

    textAt(
        94,
        10,
        "%s",
        state
    );

    oled.drawHLine(
        0,
        13,
        128
    );

    unsigned int sec = d.seconds;

    oled.setFont(
        u8g2_font_helvB12_tf
    );

    centerText(
        31,
        "%02u:%02u:%02u",
        sec / 3600,
        sec / 60 % 60,
        sec % 60
    );

    oled.setFont(
        u8g2_font_6x12_tf
    );

    if (!d.hr.time)
    {
        centerText(
            45,
            "Sensor offline"
        );
    }
    else if (!d.hr.finger)
    {
        centerText(
            45,
            "Place Finger"
        );
    }
    else if (
        d.hr.n < 5 ||
        d.stableZone < 0
    )
    {
        centerText(
            45,
            "Measuring %d/5",
            d.hr.n
        );
    }
    else
    {
        textAt(
            2,
            45,
            "%.0f BPM",
            d.hr.bpm
        );

        textAt(
            79,
            45,
            "ZONE %d",
            d.stableZone
        );
    }

    oled.drawBox(
        0,
        49,
        128,
        15
    );

    oled.setDrawColor(0);

    if (!d.started)
    {
        centerText(
            60,
            "PRESS TO START"
        );
    }
    else if (!d.running)
    {
        centerText(
            60,
            "PAUSED"
        );
    }
    else if (d.stableZone < 0)
    {
        centerText(
            60,
            "TARGET ZONE %d",
            d.cfg.zone
        );
    }
    else if (
        d.stableZone < d.cfg.zone
    )
    {
        centerText(
            60,
            "LOW - TARGET Z%d",
            d.cfg.zone
        );
    }
    else if (
        d.stableZone > d.cfg.zone
    )
    {
        centerText(
            60,
            "HIGH - TARGET Z%d",
            d.cfg.zone
        );
    }
    else
    {
        centerText(
            60,
            "ON TARGET"
        );
    }

    oled.setDrawColor(1);
}

// ── 37. OLED 設定頁面 ──

void drawSettings(const DisplayData &d)
{
    if (!d.saved)
    {
        drawHeader("SAVE ERROR");
    }
    else if (d.edit)
    {
        drawHeader("EDIT - PRESS SAVE");
    }
    else
    {
        drawHeader("SETTINGS");
    }

    char buf[32];

    snprintf(
        buf,
        sizeof(buf),
        "%c Age        %d",
        d.edit && d.row == 0 ? '*' : ' ',
        d.cfg.age
    );

    drawMenuItem(
        15,
        buf,
        d.row == 0
    );

    snprintf(
        buf,
        sizeof(buf),
        "%c Target     Z%d",
        d.edit && d.row == 1 ? '*' : ' ',
        d.cfg.zone
    );

    drawMenuItem(
        27,
        buf,
        d.row == 1
    );

    snprintf(
        buf,
        sizeof(buf),
        "%c Timer      %s",
        d.edit && d.row == 2 ? '*' : ' ',
        d.cfg.down ? "Down" : "Up"
    );

    drawMenuItem(
        39,
        buf,
        d.row == 2
    );

    snprintf(
        buf,
        sizeof(buf),
        "%c Time       %d min",
        d.edit && d.row == 3 ? '*' : ' ',
        d.cfg.minutes
    );

    drawMenuItem(
        51,
        buf,
        d.row == 3
    );
}

// ── 38. OLED 歷史紀錄 ──

void drawHistory(const DisplayData &d)
{
    oled.setFont(
        u8g2_font_6x12_tf
    );

    if (!d.recordCount)
    {
        drawHeader("HISTORY");
        centerText(38, "No Records");
        centerText(57, "Press to Back");

        return;
    }

    const Record &r = d.record;

    if (!d.saved)
    {
        drawHeader("SAVE ERROR");
    }
    else if (d.page == RESULT)
    {
        drawHeader("WORKOUT SAVED");
    }
    else
    {
        textAt(
            0,
            10,
            "HISTORY #%lu",
            (unsigned long)r.id
        );

        textAt(
            100,
            10,
            "%d/%d",
            d.hist + 1,
            int(d.recordCount)
        );

        oled.drawHLine(
            0,
            13,
            128
        );
    }

    unsigned int sec = r.seconds;

    textAt(
        1,
        25,
        "%s  %02u:%02u:%02u",
        r.cfg.down ? "DOWN" : "UP",
        sec / 3600,
        sec / 60 % 60,
        sec % 60
    );

    if (r.n > 0)
    {
        textAt(
            1,
            37,
            "AVG       %.1f BPM",
            float(r.sum) / r.n
        );

        textAt(
            1,
            49,
            "MAX       %u BPM",
            unsigned(r.peak)
        );

        textAt(
            1,
            61,
            "ZONE %d HIT  %.1f%%",
            r.cfg.zone,
            100.0f * r.hit / r.n
        );
    }
    else
    {
        textAt(1, 37, "AVG       -- BPM");
        textAt(1, 49, "MAX       -- BPM");
        textAt(1, 61, "ZONE HIT  --");
    }
}

// ── 39. OLED 畫面更新 ──

void renderDisplay(const DisplayData &d)
{
    oled.clearBuffer();

    oled.setDrawColor(1);

    switch (d.page)
    {
        case HOME:
            drawHome(d);
            break;

        case QUICK:
            drawQuick(d);
            break;

        case EXERCISE:
            drawWorkout(d);
            break;

        case SETTINGS:
            drawSettings(d);
            break;

        case HISTORY:
        case RESULT:
            drawHistory(d);
            break;
    }

    oled.sendBuffer();
}

// ==================================================
// 40. DisplayTask
// Core 1 / Priority 1
// ==================================================

void DisplayTask(void *parameter)
{
    DisplayData data;

    Serial.printf(
        "DisplayTask started on Core %d\n",
        xPortGetCoreID()
    );

    for (;;)
    {
        if (
            xQueueReceive(
                displayQueue,
                &data,
                portMAX_DELAY
            ) == pdTRUE
        )
        {
            uint32_t beginTime =
                micros();

            renderDisplay(data);

            uint32_t duration =
                micros() - beginTime;

            displayTimeUs = duration;

            uint32_t previous =
                displayMaxUs.load();

            while (
                duration > previous &&
                !displayMaxUs.compare_exchange_weak(
                    previous,
                    duration
                )
            )
            {
            }

            displayCount++;

            if (DEBUG_DISPLAY)
            {
                Serial.printf(
                    "[DISPLAY] Page:%d | "
                    "Item:%d | Time:%.2f ms\n",
                    int(data.page),
                    data.item,
                    duration / 1000.0f
                );
            }

            vTaskDelay(1);
        }
    }
}

// ── 41. RTOS Task 資訊 ──

void printTaskInfo(
    const char *name,
    TaskHandle_t handle,
    int core,
    uint32_t count
)
{
    if (handle == nullptr)
    {
        return;
    }

    UBaseType_t priority =
        uxTaskPriorityGet(handle);

    UBaseType_t stack =
        uxTaskGetStackHighWaterMark(handle);

    Serial.printf(
        "%-15s %-5d %-5u %-10lu %-8u\n",
        name,
        core,
        (unsigned int)priority,
        (unsigned long)count,
        (unsigned int)stack
    );
}

// ── 42. RTOS 效能監測 ──

void printRTOS(uint64_t interval)
{
    uint32_t sc =
        sensorCount.exchange(0);

    uint32_t samples =
        sampleCount.exchange(0);

    uint32_t ic =
        inputCount.exchange(0);

    uint32_t vc =
        vibrationCount.exchange(0);

    uint32_t dc =
        displayCount.exchange(0);

    uint32_t rc =
        rgbCount.exchange(0);

    uint32_t ec =
        encoderEvents.exchange(0);

    uint32_t lost =
        droppedEvents.exchange(0);

    uint32_t mc =
        controlCount;

    controlCount = 0;

    uint32_t maxDisplay =
        displayMaxUs.exchange(0);

    uint32_t maxControl =
        controlMaxPeriodUs;

    controlMaxPeriodUs = 0;

    float realFs = 0;
    float controlPeriod = 0;
    float displayFPS = 0;

    if (interval > 0)
    {
        realFs =
            samples * 1000.0f / interval;

        displayFPS =
            dc * 1000.0f / interval;
    }

    if (mc > 0)
    {
        controlPeriod =
            float(interval) / mc;
    }

    Serial.println();

    Serial.println(
        "================================================"
    );

    Serial.printf(
        "RTOS MONITOR | Interval: %llu ms\n",
        (unsigned long long)interval
    );

    Serial.println(
        "================================================"
    );

    Serial.println(
        "Task            Core  Pri   Count      StackMin"
    );

    printTaskInfo(
        "SensorTask",
        sensorHandle,
        0,
        sc
    );

    printTaskInfo(
        "InputTask",
        inputHandle,
        1,
        ic
    );

    printTaskInfo(
        "ControlTask",
        controlHandle,
        1,
        mc
    );

    printTaskInfo(
        "VibrationTask",
        vibrationHandle,
        1,
        vc
    );

    printTaskInfo(
        "RGBTask",
        rgbHandle,
        0,
        rc
    );

    printTaskInfo(
        "DisplayTask",
        displayHandle,
        1,
        dc
    );

    Serial.println(
        "------------------------------------------------"
    );

    Serial.printf(
        "Total Samples    : %lu\n",
        (unsigned long)samples
    );

    Serial.printf(
        "Sampling Rate    : %.2f Hz\n",
        realFs
    );

    Serial.printf(
        "Control Period   : %.2f ms\n",
        controlPeriod
    );

    Serial.printf(
        "Control Max Gap  : %.2f ms\n",
        maxControl / 1000.0f
    );

    Serial.printf(
        "OLED Last Time   : %.2f ms\n",
        displayTimeUs.load() / 1000.0f
    );

    Serial.printf(
        "OLED Max Time    : %.2f ms\n",
        maxDisplay / 1000.0f
    );

    Serial.printf(
        "OLED FPS         : %.2f\n",
        displayFPS
    );

    Serial.printf(
        "Encoder Events   : %lu\n",
        (unsigned long)ec
    );

    Serial.printf(
        "Dropped Events   : %lu\n",
        (unsigned long)lost
    );

    Serial.printf(
        "Free Heap        : %u bytes\n",
        ESP.getFreeHeap()
    );

    Serial.printf(
        "Minimum Heap     : %u bytes\n",
        ESP.getMinFreeHeap()
    );

    Serial.printf(
        "Event Queue      : %u\n",
        (unsigned int)
        uxQueueMessagesWaiting(events)
    );

    Serial.printf(
        "Display Queue    : %u\n",
        (unsigned int)
        uxQueueMessagesWaiting(displayQueue)
    );

    Serial.printf(
        "Motor Queue      : %u\n",
        (unsigned int)
        uxQueueMessagesWaiting(motorQueue)
    );

    Serial.printf(
        "RGB Queue        : %u\n",
        (unsigned int)
        uxQueueMessagesWaiting(rgbQueue)
    );

    Serial.printf(
        "Motor Active     : %d\n",
        int(motorActive.load())
    );

    Serial.println(
        "================================================"
    );

    Serial.println();
}

// ==================================================
// 43. ControlTask
// Core 1 / Priority 3
// ==================================================

void ControlTask(void *parameter)
{
    uint64_t debug = 0;

    uint64_t lastRTOS = msNow();

    uint64_t lastDisplay = 0;

    uint32_t lastControlUs =
        micros();

    uint32_t lastShownSeconds =
        UINT32_MAX;

    int lastBPM = -1;
    int lastZone = -2;
    int lastN = -1;

    bool lastFinger = false;
    bool lastOnline = false;

    bool needRedraw = true;

    TickType_t lastWakeTime =
        xTaskGetTickCount();

    Serial.printf(
        "ControlTask started on Core %d\n",
        xPortGetCoreID()
    );

    for (;;)
    {
        // ------------------------------------------
        // 控制任務週期監測
        // ------------------------------------------

        uint32_t nowUs = micros();

        uint32_t gap =
            nowUs - lastControlUs;

        lastControlUs = nowUs;

        if (gap > controlMaxPeriodUs)
        {
            controlMaxPeriodUs = gap;
        }

        controlCount++;

        // ------------------------------------------
        // 接收心率資料
        // ------------------------------------------

        xQueuePeek(
            readings,
            &hr,
            0
        );

        uint64_t t = msNow();

        if (t - hr.time > 500)
        {
            hr = Reading{};
        }

        getStableZone(
            hr.bpm,
            db.cfg.age
        );

        // ------------------------------------------
        // 運動計時與資料紀錄
        // ------------------------------------------

        if (
            page == EXERCISE &&
            workout.running
        )
        {
            uint64_t sec =
                workout.elapsed(t) / 1000;

            if (sec >= nextLog)
            {
                workout.add(
                    hr.bpm,
                    stableZone
                );

                nextLog = sec + 1;
            }

            if (workout.due(t))
            {
                finishWorkout(t);

                needRedraw = true;
            }
        }

        // ------------------------------------------
        // 接收旋轉編碼器事件
        // ------------------------------------------

        Action a;

        while (
            xQueueReceive(
                events,
                &a,
                0
            ) == pdTRUE
        )
        {
            t = msNow();
            handle(a, t);

            needRedraw = true;

            if (DEBUG_CONTROL)
            {
                Serial.printf(
                    "[CONTROL] %s | "
                    "Page:%d | Item:%d | "
                    "Row:%d | Edit:%d\n",
                    actionName(a),
                    int(page),
                    item,
                    row,
                    int(edit)
                );
            }
        }

        t = msNow();

        getStableZone(
            hr.bpm,
            db.cfg.age
        );

        // ------------------------------------------
        // Zone 偏離震動提醒
        // ------------------------------------------

        if (
            page == EXERCISE &&
            workout.running
        )
        {
            bool valid =
                hr.finger &&
                hr.n == 5 &&
                hr.bpm > 0 &&
                stableZone >= 0;

            int delta =
                stableZone - db.cfg.zone;

            Buzz command =
                alertState.poll(
                    t,
                    valid,
                    delta
                );

            buzz(command);
        }

        // ------------------------------------------
        // 更新 RGB LED 狀態
        // ------------------------------------------

        updateRGBState();

        // ------------------------------------------
        // 計時數字改變時更新 OLED
        // ------------------------------------------

        if (page == EXERCISE)
        {
            uint32_t currentSeconds =
                workout.shown(t);

            if (
                currentSeconds !=
                lastShownSeconds
            )
            {
                lastShownSeconds =
                    currentSeconds;

                needRedraw = true;
            }
        }
        else
        {
            lastShownSeconds =
                UINT32_MAX;
        }

        // ------------------------------------------
        // 心率資料變化時更新 OLED
        // ------------------------------------------

        if (
            page == QUICK ||
            page == EXERCISE
        )
        {
            int currentBPM =
                lroundf(hr.bpm);

            bool online =
                hr.time != 0;

            if (
                currentBPM != lastBPM ||
                stableZone != lastZone ||
                hr.n != lastN ||
                hr.finger != lastFinger ||
                online != lastOnline
            )
            {
                if (
                    t - lastDisplay
                    >= OLED_INTERVAL
                )
                {
                    needRedraw = true;
                }
            }
        }

        // ------------------------------------------
        // 傳送顯示資料
        // ------------------------------------------

        if (needRedraw)
        {
            sendDisplayData(t);

            lastDisplay = t;

            lastBPM = lroundf(hr.bpm);

            lastZone = stableZone;

            lastN = hr.n;

            lastFinger = hr.finger;

            lastOnline = hr.time != 0;

            needRedraw = false;
        }

        // ------------------------------------------
        // 每秒輸出心率資料
        // ------------------------------------------

        if (t >= debug)
        {
            Serial.printf(
                "[%lu ms] "
                "Fs %.1f | "
                "Finger %d | "
                "N %d | "
                "BPM %.1f | "
                "RawZone %d | "
                "StableZone %d | "
                "Target %d | "
                "Page %d | "
                "Item %d | "
                "Records %u\n",
                millis(),
                hr.fs,
                int(hr.finger),
                hr.n,
                hr.bpm,

                zoneOf(
                    hr.bpm,
                    db.cfg.age
                ),
                stableZone,
                db.cfg.zone,
                int(page),
                item,

                unsigned(db.count)
            );

            debug =
                t + DEBUG_INTERVAL;
        }

        // ------------------------------------------
        // 每五秒 RTOS 監測
        // ------------------------------------------

        if (t - lastRTOS >= RTOS_INTERVAL)
        {
            printRTOS(t - lastRTOS);

            lastRTOS = t;
        }

        // ------------------------------------------
        // 固定 10 ms 執行週期
        // ------------------------------------------

        vTaskDelayUntil(
            &lastWakeTime,
            pdMS_TO_TICKS(10)
        );
    }
}

// ── 44. 錯誤處理 ──

void fatal(const char *msg)
{
    Serial.println(msg);

    digitalWrite(
        MOTOR_PIN,
        LOW
    );

    if (rgbHandle != nullptr)
    {
        vTaskSuspend(rgbHandle);
    }
    setRGB(100, 0, 0);

    oled.clearBuffer();

    oled.setFont(
        u8g2_font_6x12_tf
    );

    centerText(
        32,
        "%s",
        msg
    );

    oled.sendBuffer();

    while (true)
    {
        delay(1000);
    }
}

// ── 45. 系統初始化 ──

void setup()
{
    Serial.setTxBufferSize(2048);

    Serial.begin(115200);

    // ----------------------------------------------
    // GPIO 初始化
    // ----------------------------------------------

    pinMode(
        ENC_CLK,
        INPUT_PULLUP
    );

    pinMode(
        ENC_DT,
        INPUT_PULLUP
    );

    pinMode(
        ENC_SW,
        INPUT_PULLUP
    );

    pinMode(
        MOTOR_PIN,
        OUTPUT
    );

    digitalWrite(
        MOTOR_PIN,
        LOW
    );

    // ----------------------------------------------
    // RGB LED 初始化
    // ----------------------------------------------

    initRGB();

    // ----------------------------------------------
    // OLED 軟體 I2C 初始化
    // 保留先前測試成功的設定
    // ----------------------------------------------

    oled.setBusClock(50000);

    oled.setI2CAddress(
        0x3C << 1
    );

    oled.begin();

    Serial.println(
        "OLED SW I2C Initialized"
    );

    // ----------------------------------------------
    // 開機畫面
    // ----------------------------------------------

    oled.clearBuffer();
    drawHeart(56, 3);

    oled.setFont(
        u8g2_font_helvB12_tf
    );

    centerText(
        38,
        "ZONEFIT"
    );

    oled.setFont(
        u8g2_font_6x12_tf
    );

    centerText(
        55,
        "Initializing..."
    );

    oled.sendBuffer();

    // ----------------------------------------------
    // 開機 RGB 自我測試
    // ----------------------------------------------

    setRGB(
        ZONEFIT_LED_BRIGHTNESS,
        0,
        0
    );

    delay(300);

    setRGB(
        0,
        ZONEFIT_LED_BRIGHTNESS,
        0
    );

    delay(300);

    setRGB(
        0,
        0,
        ZONEFIT_LED_BRIGHTNESS
    );

    delay(300);
    setRGB(0, 0, 0);

    // ----------------------------------------------
    // NVS 初始化
    // ----------------------------------------------

    loadData();

    // ----------------------------------------------
    // 建立五個 Queue
    // ----------------------------------------------

    events = xQueueCreate(
        32,
        sizeof(Action)
    );

    readings = xQueueCreate(
        1,
        sizeof(Reading)
    );

    motorQueue = xQueueCreate(
        1,
        sizeof(Buzz)
    );

    displayQueue = xQueueCreate(
        1,
        sizeof(DisplayData)
    );

    rgbQueue = xQueueCreate(
        1,
        sizeof(RGBData)
    );

    if (
        !events ||
        !readings ||
        !motorQueue ||
        !displayQueue ||
        !rgbQueue
    )
    {
        fatal("Queue Error");
    }

    // ----------------------------------------------
    // MAX30102 初始化
    // ----------------------------------------------

    Wire.begin(
        MAX_SDA,
        MAX_SCL,
        50000
    );

    if (
        !sensor.begin(
            Wire,
            50000
        )
    )
    {
        fatal("MAX30102 Error");
    }

    sensor.setup(
        0x1F,
        4,
        2,
        400,
        411,
        4096
    );

    Serial.println(
        "MAX30102 Connected"
    );

    // ----------------------------------------------
    // Task 1：SensorTask
    // Core 0 / Priority 4
    // ----------------------------------------------

    if (
        xTaskCreatePinnedToCore(
            SensorTask,
            "SensorTask",
            4096,
            NULL,
            4,
            &sensorHandle,
            0
        ) != pdPASS
    )
    {
        fatal("Sensor Task Error");
    }

    // ----------------------------------------------
    // Task 2：InputTask
    // Core 1 / Priority 4
    // ----------------------------------------------

    if (
        xTaskCreatePinnedToCore(
            InputTask,
            "InputTask",
            4096,
            NULL,
            4,
            &inputHandle,
            1
        ) != pdPASS
    )
    {
        fatal("Input Task Error");
    }

    // ----------------------------------------------
    // Task 3：VibrationTask
    // Core 1 / Priority 2
    // ----------------------------------------------

    if (
        xTaskCreatePinnedToCore(
            VibrationTask,
            "VibrationTask",
            3072,
            NULL,
            2,
            &vibrationHandle,
            1
        ) != pdPASS
    )
    {
        fatal("Motor Task Error");
    }

    // ----------------------------------------------
    // Task 4：DisplayTask
    // Core 1 / Priority 1
    // ----------------------------------------------

    if (
        xTaskCreatePinnedToCore(
            DisplayTask,
            "DisplayTask",
            6144,
            NULL,
            1,
            &displayHandle,
            1
        ) != pdPASS
    )
    {
        fatal("Display Task Error");
    }

    // ----------------------------------------------
    // Task 5：RGBTask
    // Core 0 / Priority 2
    // ----------------------------------------------

    if (
        xTaskCreatePinnedToCore(
            RGBTask,
            "RGBTask",
            4096,
            NULL,
            2,
            &rgbHandle,
            0
        ) != pdPASS
    )
    {
        fatal("RGB Task Error");
    }

    // ----------------------------------------------
    // Task 6：ControlTask
    // Core 1 / Priority 3
    // ----------------------------------------------

    if (
        xTaskCreatePinnedToCore(
            ControlTask,
            "ControlTask",
            8192,
            NULL,
            3,
            &controlHandle,
            1
        ) != pdPASS
    )
    {
        fatal("Control Task Error");
    }

    Serial.println(
        "================================"
    );

    Serial.println(
        "ZONEFIT SYSTEM READY"
    );

    Serial.println(
        "OLED MODE: SOFTWARE I2C"
    );

    Serial.println(
        "RGB PWM ENABLED"
    );

    Serial.println(
        "6 APPLICATION TASKS"
    );

    Serial.println(
        "5 FREERTOS QUEUES"
    );

    Serial.println(
        "================================"
    );
}

// ==================================================
// 46. Arduino 主迴圈
// 主要功能由六個 FreeRTOS Task 執行
// ==================================================

void loop()
{
    vTaskDelay(
        pdMS_TO_TICKS(1000)
    );
}
