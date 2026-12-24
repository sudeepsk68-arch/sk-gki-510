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

#define DEVICE_NAME "sk_ro_mem"
#define IOCTL_READ_MEM _IOWR('S', 0x44, struct ro_copy_req)

struct ro_copy_req {
    __s32 pid;
    __u32 _pad;
    __u64 addr;
    __u64 buf;
    __u64 size;
};

static long ro_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
    struct ro_copy_req req;
    struct pid *pid_struct;
    struct task_struct *task;
    void *kbuf;
    int copied;

    if (cmd != IOCTL_READ_MEM)
        return -EINVAL;

    if (copy_from_user(&req, (void __user *)arg, sizeof(req)))
        return -EFAULT;

    if (req.size == 0 || req.size > 4096)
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

    /* Strictly read-only: gup_flags = 0 */
    copied = access_process_vm(task, (unsigned long)req.addr, kbuf, (int)req.size, 0);
    put_task_struct(task);

    if (copied <= 0) {
        kfree(kbuf);
        return -EIO;
    }

    if (copy_to_user((void __user *)req.buf, kbuf, (size_t)copied)) {
        kfree(kbuf);
        return -EFAULT;
    }

    kfree(kbuf);
    return 0;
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
    int ret = misc_register(&ro_misc);
    if (ret)
        return ret;
    pr_info("sk_ro_mem: loaded (read-only)\n");
    return 0;
}

static void __exit ro_driver_exit(void)
{
    misc_deregister(&ro_misc);
    pr_info("sk_ro_mem: unloaded\n");
}

module_init(ro_driver_init);
module_exit(ro_driver_exit);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("SUDEEPSK44");
MODULE_DESCRIPTION("Minimal Read-Only Memory Interface");
