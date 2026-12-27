#ifndef PORTFOLIO_TEST_ZEPHYR_KERNEL_H
#define PORTFOLIO_TEST_ZEPHYR_KERNEL_H

#include <stddef.h>
#include <stdint.h>
#define ARG_UNUSED(value) ((void)(value))
#define K_NO_WAIT 0
#define K_FOREVER (-1)
#define K_MSEC(milliseconds) (milliseconds)
#define K_MSGQ_DEFINE(name, item_size, item_count, alignment) \
  struct k_msgq name = { (item_size), (item_count), (alignment) }
#define K_MUTEX_DEFINE(name) struct k_mutex name
#define K_THREAD_STACK_DEFINE(name, size) unsigned char name[size]
#define K_THREAD_STACK_SIZEOF(name) sizeof(name)
typedef unsigned char k_thread_stack_t;
struct k_msgq { size_t item_size; size_t item_count; size_t alignment; };
struct k_mutex { int initialized; };
struct k_thread { int initialized; };
typedef void (*k_thread_entry_t)(void *, void *, void *);
int k_msgq_put(struct k_msgq *queue, const void *data, int32_t timeout);
int k_msgq_get(struct k_msgq *queue, void *data, int32_t timeout);
int k_mutex_lock(struct k_mutex *mutex, int32_t timeout);
int k_mutex_unlock(struct k_mutex *mutex);
void k_sleep(int32_t duration);
struct k_thread *k_thread_create(
    struct k_thread *thread, k_thread_stack_t *stack, size_t stack_size,
    k_thread_entry_t entry, void *a, void *b, void *c, int priority,
    uint32_t options, int32_t delay);

#endif
