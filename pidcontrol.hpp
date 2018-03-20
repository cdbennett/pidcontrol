/**
 * @file    pidcontrol.hpp
 * @brief   PID controller
 */

#ifndef PIDCONTROL_HPP_INCLUDED
#define PIDCONTROL_HPP_INCLUDED

// Requirements:
// We assume that int is at least 16 bits so it can store
// a Q7.8 fixed-point value.

namespace pidcontrol {

class Tuning
{
public:
    Tuning()
        : m_kp(0)
        , m_ki(0)
        , m_kd(0)
    {
    }

    Tuning(int kp, int ki, int kd)
        : m_kp(kp)
        , m_ki(ki)
        , m_kd(kd)
    {
    }

    int kp() const
    {
        return m_kp;
    }

    void set_kp(int kpNew)
    {
        m_kp = kpNew;
    }

    int ki() const
    {
        return m_ki;
    }

    void set_ki(int kiNew)
    {
        m_ki = kiNew;
    }

    int kd() const
    {
        return m_kd;
    }

    void set_kd(int kdNew)
    {
        m_kd = kdNew;
    }

private:
    int m_kp;           // (Q7.8) Proportional tuning parameter Kp
    int m_ki;           // (Q7.8) Integral tuning parameter Ki
    int m_kd;           // (Q7.8) Derivative tuning parameter Kd
};

inline const Tuning& operator*=(Tuning& t, int scalar)
{
    t.set_kp(scalar * t.kp());
    t.set_ki(scalar * t.ki());
    t.set_kd(scalar * t.kd());
    return t;
}

inline Tuning operator*(int scalar, const Tuning& t)
{
    return Tuning(
               scalar * t.kp(),
               scalar * t.ki(),
               scalar * t.kd());
}

class Controller
{
public:
    Controller();
    void set_setpoint(int new_setpoint);
    int setpoint() const;
    void set_input(int new_input);
    int input() const;
    void compute();
    int output() const;
    void set_tuning(const Tuning& tuning);
    Tuning tuning() const;

    /**
     * Set the sample period.
     *
     * An accurate sample period is necessary to properly compute the PID
     * algorithm.
     *
     * @param[in] newvalue the sample period, in units of time duration
     */
    void set_sample_interval(int newvalue);

    /**
     * Get the sample period.
     *
     * @return the sample period, in units of time duration
     */
    int sample_interval() const;

    /**
     * Set the controller direction (positive or negative control)
     *
     * This relates the effect of the manipulated variable (MV) on the process
     * value (PV).  If an increasing MV (controller output) will tend to
     * increase PV (controller input) as well, then it is a positive control.
     * If increasing MV tends to decrease PV, then it is negative control.
     *
     * @param[in] newdirection 1 for positive control, -1 for negative
     */
    void set_direction(int newdirection);

    /**
     * Get the controller direction (positive or negative control).
     *
     * See set_direction() for details on positive and negative control.
     *
     * @return 1 for positive control, -1 for negative
     */
    int direction() const;

    /**
     * Set the output limits.
     *
     * The output (manipulated variable) is constrained to the range
     * [minout, maxout].  If the limits are reached, anti-windup
     * prevents integral accumulation while in the limiting state.
     * This avoids the severe problems that windup can induce.
     */
    void set_output_limits(int minout, int maxout);

    /**
     * Enable or disable the controller.
     * When the controller is disabled, the input will be ignored,
     * and the output value will remain constant.
     */
    void set_enabled(bool enable);

    /**
     * Query the controller enable state.
     */
    bool enabled() const;

    /**
     * Get the integral term from the last step.
     * This is useful for diagnostic purposes.
     */
    int iterm() const;

private:
    void recalculate_cached_values();
    void reset_pid();


    int m_input;          // (Q7.8) Current input value (PV = process value)
    int m_output;         // (Q7.8) Current output value (MV = manipulated variable)
    int m_outputMin;      // (Q7.8) Output lower limit
    int m_outputMax;      // (Q7.8) Output upper limit
    int m_setpoint;       // (Q7.8) Setpoint (SP)
    // The direction means, in what direction does a change in MV affect PV?
    int m_controllerDirection;  // 1 for noninverted, -1 for inverted output
    // Tuning parameters.
    Tuning m_tuning;
    // Cached tuning values.
    int m_ki_dt;          // (Q7.8) Kd * sampleInterval
    int m_kd_over_dt;     // (Q7.8) Kd / sampleInterval
    // Sample interval in seconds.
    // Set this to the interval at which the compute function will be called.
    int m_sampleInterval; // (Q7.8) seconds
    // The Ki term of output calculation, kept as a running integration
    // so that changes to the Ki factor only affect future integral error
    // and does not retroactively change the past error sum.
    int m_Iterm;          // (Q7.8)
    // Last input value, kept to calculate the derivative d(Input)/dt.
    int m_lastInput;      // (Q7.8)
    // Is the PID controller enabled?
    bool m_enabled;
};


}  // End namespace pidcontrol

#endif // PIDCONTROL_HPP_INCLUDED
