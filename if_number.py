"""...........................................................
-- Engineer: Andres Flores
-- Description:  functions check whether a given value can be converted to a float or an integer
-- (finite numbers only: nan and inf are rejected)
................................................................"""
import math


def is_number_float(value):
    try:
        return math.isfinite(float(value))
    except (ValueError, TypeError):
        return False


def is_number_int(value):
    try:
        int(value)
        return True
    except (ValueError, TypeError):
        return False
