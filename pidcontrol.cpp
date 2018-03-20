/**
 * @file    pidcontrol.cpp
 * @brief   PID controller
 */

// Module interface header
#include <pidcontrol.hpp>

// C Standard Library headers
#include <stdint.h>


// =======================================================================
// Private function declarations
// =======================================================================

namespace {

static int clamp(int u, int minval, int maxval);

}



// =======================================================================
// Private constants
// =======================================================================

namespace {

const bool suspend_integration_at_saturation = false;

}



namespace pidcontrol {

// =======================================================================
// Function definitions
// =======================================================================

Controller::Controller()
    : m_input(0)
    , m_output(0)
    , m_outputMin(0)
    , m_outputMax(0)
    , m_setpoint(0)
    , m_controllerDirection(1)
    , m_tuning(0, 0, 0)
    , m_ki_dt(0)
    , m_kd_over_dt(0)
    , m_sampleInterval(256)
    , m_Iterm(0)
    , m_lastInput(0)
    , m_enabled(false)
{
}

void Controller::set_setpoint(int new_setpoint)
{
    m_setpoint = new_setpoint;
}

int Controller::setpoint() const
{
    return m_setpoint;
}

void Controller::set_input(int new_input)
{
    m_input = new_input;
}

int Controller::input() const
{
    return m_input;
}

void Controller::compute()
{
    if (!m_enabled)
    {
        return;
    }

    // Compute error values.
    int const error = m_setpoint - m_input;   // (Q7.8) Current error

    // Calculate D term using derivative of process value, not error.
    // This avoids derivative kick when the setpoint changes.
    // We subtract Kd * d(Input)/dt instead of adding Kd * d(Error)/dt.
    int const dInput = m_input - m_lastInput;  // (Q7.8) Derivative of input d(Input)/dt

    // Compute the PID output.
    int const outUnsat =  // (Q7.8) Unsaturated output
        (int)(((int32_t)m_tuning.kp() * error) >> 8)   // Q7.8 * Q7.8 -> Q14.16; >>8 -> Q14.8
        + m_Iterm                             // Q7.8
        - (int)(((int32_t)m_kd_over_dt * dInput) >> 8);  // Q7.8 * Q7.8 -> Q14.16; >>8 -> Q14.8

    // Handle saturation of output.
    int const outSat = clamp(outUnsat, m_outputMin, m_outputMax);  // (Q7.8) Saturated output
    // Update the manipulated value (MV).
    m_output = outSat;

    // Clear the I-term if integral control is disabled.
    if (m_tuning.ki() == 0)
    {
        m_Iterm = 0;
    }

    // Accumulate the integral term (I-term).
    if (!suspend_integration_at_saturation || outUnsat == outSat)
    {
        // Note anti-windup: freeze integration while saturated.
        // Step the integration.
        int const newIterm =
            m_Iterm +
            (int)(((int32_t)error * m_ki_dt) >> 8);
        // Q7.8 * Q7.8 -> Q14.16; >>8 -> Q14.8

        // Limit the I term to prevent overflow.
        m_Iterm = clamp(newIterm, -32767, 32767);
    }

    // Update stored state for the next time step.
    m_lastInput = m_input;
}

int Controller::output() const
{
    return m_output;
}

void Controller::set_tuning(const Tuning& tuning)
{
    // All tuning variables must have the same sign.
    // Use the PidController.controllerDirection flag to configure for
    // inverted output configuration which just inverts the coefficient signs.
    if (tuning.kp() < 0 || tuning.ki() < 0 || tuning.kd() < 0)
    {
        return; // Invalid tuning parameters: must be nonnegative.
    }

    // Apply direction to invert the sign of the tuning variables
    // if the output is an inverse process.
    m_tuning = m_controllerDirection * tuning;
    // int * Q8 -> Q8 (scalar multiplication of a vector)

    // Store the tuning variables, adjusted based on sample interval.
    // Cached values used in PID computation.
    recalculate_cached_values();
}

Tuning Controller::tuning() const
{
    // Back out the direction sign adjustment.
    // int * Q8 -> Q8
    return m_controllerDirection * m_tuning;
}

void Controller::recalculate_cached_values()
{
    if (m_sampleInterval <= 0)
    {
        // Avoid a divide by zero below.
        return;  // Invalid sampleInterval: must be positive.
    }

    // Scalar * time (s).
    // Q7.8 * Q7.8 -> Q14.16; >>8 -> Q14.8
    m_ki_dt = (int)(((int32_t)m_tuning.ki() * m_sampleInterval) >> 8);

    // Scalar / time (s).
    // (Q7.8 << 8 = Q7.16) / Q7.8 -> Q(IN+FD . FN-FD)=Q15.8
    m_kd_over_dt = (int)(((int32_t)m_tuning.kd() << 8) / m_sampleInterval);
}

void Controller::set_sample_interval(int newvalue)
{
    if (newvalue > 0)
    {
        // Store the new sample interval.
        m_sampleInterval = newvalue;

        // Recalculate cached integral and derivative values
        // to compensate for the change in sample time as applied in
        // pidcontroller_SetTuning().
        recalculate_cached_values();
    }
}

void Controller::set_direction(int newdirection)
{
    m_controllerDirection = newdirection;
}

int Controller::direction() const
{
    return m_controllerDirection;
}

void Controller::set_output_limits(int minout, int maxout)
{
    if (minout <= maxout)
    {
        // Store the new limits.
        m_outputMin = minout;
        m_outputMax = maxout;
    }
}

void Controller::set_enabled(bool enable)
{
    if (enable && !m_enabled)
    {
        // Enabling a disabled controller. Reinitialize so that
        // any accumulated integral error and old stale process value
        // are discarded.
        reset_pid();
    }

    m_enabled = enable;
}

bool Controller::enabled() const
{
    return m_enabled;
}

int Controller::iterm() const
{
    return m_Iterm;
}

void Controller::reset_pid()
{
    m_lastInput = m_input;
    m_Iterm = 0;
}

}  // End namespace pidcontrol


namespace {

int clamp(int u, int minval, int maxval)
{
    if (u > maxval)
    {
        return maxval;
    }
    else if (u < minval)
    {
        return minval;
    }
    else
    {
        return u;
    }
}

}
