#pragma once

class Mahony
{
public:
    struct Quaternion
    {
        float w = 1.0f;
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
    };

    struct Euler
    {
        float roll = 0.0f;   // rad
        float pitch = 0.0f;  // rad
        float yaw = 0.0f;    // rad，相对初始航向
    };

    explicit Mahony(float kp);

    // 根据静止时的加速度初始化 Roll、Pitch；
    // 初始 Yaw 取 0。输入无效时返回 false。
    bool initFromAccel(float ax, float ay, float az);

    // 输入：
    // a：加速度，m/s²
    // g：已经扣除静止零偏的角速度，rad/s
    // dt：距上次更新的实际时间，秒
    bool update(float ax, float ay, float az,
                float gx, float gy, float gz,
                float dt);

    Quaternion quaternion() const;
    Euler euler() const;

    // 清除姿态状态，使用前需重新初始化。
    void reset();

private:
    float kp_;
    Quaternion q_{};
    bool initialized_ = false;
};


