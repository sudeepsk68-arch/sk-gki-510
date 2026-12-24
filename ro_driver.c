#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/sched.h>
#include <linux/sched/task.h>
#include <linux/pid.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/types.h>

#define DEVICE_NAME "hw_mm_ctl"
#define MAX_SINGLE_READ 65536U
#define MAX_BATCH_ITEMS 64U

struct ro_copy_req {
    __s32 pid;
    __u32 _pad;
    __u64 addr;
    __u64 buf;
    __u64 size;
};

struct ro_batch_item {
    __u64 addr;
    __u64 buf;
    __u64 size;
};

struct ro_batch_req {
    __s32 pid;
    __u32 count;
    __u64 items; /* pointer to array of ro_batch_item */
};

#define IOCTL_READ_MEM       _IOWR('S', 0x44, struct ro_copy_req)
#define IOCTL_READ_MEM_BATCH _IOWR('S', 0x45, struct ro_batch_req)

static int read_target_range(struct task_struct *task, __u64 addr, __u64 dst, __u64 size, void *kbuf)
{
    int copied;

    if (size == 0 || size > MAX_SINGLE_READ)
        return -EINVAL;

    /* Read-only path only (gup_flags = 0). */
    copied = access_process_vm(task, (unsigned long)addr, kbuf, (int)size, 0);
    if (copied <= 0)
        return -EIO;

    if (copy_to_user((void __user *)(unsigned long)dst, kbuf, (size_t)copied))
        return -EFAULT;

    return 0;
}

static long ro_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
    struct pid *pid_struct;
    struct task_struct *task;
    void *kbuf;
    int ret = 0;

    if (cmd == IOCTL_READ_MEM) {
        struct ro_copy_req req;

        if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
            return -EFAULT;

        if (req.size == 0 || req.size > MAX_SINGLE_READ)
            return -EINVAL;

        pid_struct = find_get_pid((pid_t)req.pid);
        if (!pid_struct)
            return -ESRCH;

        task = get_pid_task(pid_struct, PIDTYPE_PID);
        put_pid(pid_struct);
        if (!task)
            return -ESRCH;

        kbuf = kmalloc((size_t)req.size, GFP_KERNEL);
        if (!kbuf) {
            put_task_struct(task);
            return -ENOMEM;
        }

        ret = read_target_range(task, req.addr, req.buf, req.size, kbuf);
        kfree(kbuf);
        put_task_struct(task);
        return ret;
    }

    if (cmd == IOCTL_READ_MEM_BATCH) {
        struct ro_batch_req breq;
        struct ro_batch_item *items;
        __u32 i;

        if (copy_from_user(&breq, (void __user *)arg, sizeof(breq)))
            return -EFAULT;

        if (breq.count == 0 || breq.count > MAX_BATCH_ITEMS)
            return -EINVAL;

        items = kmalloc_array(breq.count, sizeof(*items), GFP_KERNEL);
        if (!items)
            return -ENOMEM;

        if (copy_from_user(items, (void __user *)(unsigned long)breq.items,
                           sizeof(*items) * breq.count)) {
            kfree(items);
            return -EFAULT;
        }

        pid_struct = find_get_pid((pid_t)breq.pid);
        if (!pid_struct) {
            kfree(items);
            return -ESRCH;
        }

        task = get_pid_task(pid_struct, PIDTYPE_PID);
        put_pid(pid_struct);
        if (!task) {
            kfree(items);
            return -ESRCH;
        }

        kbuf = kmalloc(MAX_SINGLE_READ, GFP_KERNEL);
        if (!kbuf) {
            put_task_struct(task);
            kfree(items);
            return -ENOMEM;
        }

        for (i = 0; i < breq.count; i++) {
            ret = read_target_range(task, items[i].addr, items[i].buf, items[i].size, kbuf);
            if (ret)
                break;
        }

        kfree(kbuf);
        put_task_struct(task);
        kfree(items);
        return ret;
    }

    return -EINVAL;
}

static const struct file_operations ro_fops = {
    .owner          = THIS_MODULE,
    .unlocked_ioctl = ro_ioctl,
    .compat_ioctl   = ro_ioctl,
};

static struct miscdevice ro_misc = {
    .minor = MISC_DYNAMIC_MINOR,
    .name  = DEVICE_NAME,
    .fops  = &ro_fops,
    .mode  = 0600,
};

static int __init ro_driver_init(void)
{
    return misc_register(&ro_misc);
}

static void __exit ro_driver_exit(void)
{
    misc_deregister(&ro_misc);
}

module_init(ro_driver_init);
module_exit(ro_driver_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("SUDEEPSK44");
MODULE_DESCRIPTION("Read-Only Memory Interface v2");
