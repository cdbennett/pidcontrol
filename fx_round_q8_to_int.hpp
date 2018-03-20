/** Round a Q8 fixed-point number to an integer. */

#ifndef FX_ROUND_Q8_TO_INT_HPP_INCLUDED
#define FX_ROUND_Q8_TO_INT_HPP_INCLUDED


/// Round a Q8 fixed-point number to an integer.
static inline int fx_round_q8_to_int(int x)
{
    return (x + (1<<7)) >> 8;
}


#endif /* FX_ROUND_Q8_TO_INT_HPP_INCLUDED */
