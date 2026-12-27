#ifndef PORTFOLIO_TEST_ZEPHYR_ATOMIC_H
#define PORTFOLIO_TEST_ZEPHYR_ATOMIC_H

typedef int atomic_t;
static inline atomic_t atomic_inc(atomic_t *value) { return ++(*value); }

#endif
