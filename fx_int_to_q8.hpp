/** Convert an integer to Q8 fixed-point. */

#ifndef FX_INT_TO_Q8_HPP_INCLUDED
#define FX_INT_TO_Q8_HPP_INCLUDED


/// Convert an integer into a Q8 fixed-point number.
static inline int fx_int_to_q8(int i)
{
    return i << 8;
}


#endif /* FX_INT_TO_Q8_HPP_INCLUDED */
