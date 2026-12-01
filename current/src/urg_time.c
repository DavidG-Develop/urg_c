#include "urg_c/urg_time.h"
#include <time.h>

void urg_walltime(unsigned long *sec, unsigned long *nsec)
{
    struct timespec now;
    clock_gettime(CLOCK_REALTIME, &now);
    *sec = (unsigned long)now.tv_sec;
    *nsec = (unsigned long)now.tv_nsec;
}

void urg_get_walltime(unsigned long long *nsec)
{
    unsigned long sec, fraction;
    urg_walltime(&sec, &fraction);
    *nsec = (unsigned long long)sec * 1000000000ULL + fraction;
}
