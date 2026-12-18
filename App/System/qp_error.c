#include "qpc.h"
#include "main.h"

Q_NORETURN Q_onError(char const * const module, int_t const id)
{
    (void)module;
    (void)id;
    Error_Handler();
    for (;;) {}
}
