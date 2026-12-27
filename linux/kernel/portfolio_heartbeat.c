// Minimal read-only diagnostic character device for an embedded Linux kernel.
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/uaccess.h>

static const char status_line[] = "robotics-portfolio: alive\n";

static ssize_t portfolio_read(struct file *file, char __user *buffer,
                              size_t length, loff_t *offset) {
  return simple_read_from_buffer(buffer, length, offset, status_line,
                                 sizeof(status_line) - 1);
}

static const struct file_operations portfolio_fops = {
    .owner = THIS_MODULE,
    .read = portfolio_read,
    .llseek = no_llseek,
};

static struct miscdevice portfolio_device = {
    .minor = MISC_DYNAMIC_MINOR,
    .name = "robotics_portfolio_status",
    .fops = &portfolio_fops,
    .mode = 0444,
};

static int __init portfolio_init(void) {
  return misc_register(&portfolio_device);
}

static void __exit portfolio_exit(void) {
  misc_deregister(&portfolio_device);
}

module_init(portfolio_init);
module_exit(portfolio_exit);
MODULE_DESCRIPTION("Read-only health endpoint for an embedded robotics device");
MODULE_AUTHOR("Amardeep Singh");
MODULE_LICENSE("GPL");
