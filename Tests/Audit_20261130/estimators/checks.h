#ifndef AUDIT_ESTIMATOR_CHECKS_H
#define AUDIT_ESTIMATOR_CHECKS_H

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void check(bool condition, const char *description)
{
    if (!condition)
    {
        fprintf(stderr, "FAIL %s\n", description);
        failures++;
    }
}

static void close_to(float value, float expected, float tolerance, const char *description)
{
    if (!(fabsf(value - expected) <= tolerance))
    {
        fprintf(stderr, "FAIL %s, actual %.9g, expected %.9g +/- %.3g\n",
                description, value, expected, tolerance);
        failures++;
    }
}

#endif
