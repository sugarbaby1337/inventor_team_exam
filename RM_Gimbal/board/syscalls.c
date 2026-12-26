/* 仅用 snprintf 写 RAM，无操作系统、无文件或标准流。 */
#include <errno.h>
#include <sys/stat.h>
#include <unistd.h>
int _close(int fd) { (void)fd; errno=EBADF; return -1; }
int _read(int fd, char *buf, int n)
{
    (void)fd; (void)buf; (void)n; errno=EBADF; return -1;
}
int _write(int fd, const char *buf, int n)
{
    (void)fd; (void)buf; (void)n; errno=EBADF; return -1;
}
int _lseek(int fd, int pos, int dir)
{
    (void)fd; (void)pos; (void)dir; errno=ESPIPE; return -1;
}
int _fstat(int fd, struct stat *s) { (void)fd; (void)s; errno=EBADF; return -1; }
int _isatty(int fd) { (void)fd; return 0; }
