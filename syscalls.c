/* No filesystem. USART1 uses DebugUart directly. */
#include <errno.h>
#include <sys/types.h>
#include <unistd.h>
int _close(int fd) { errno = EBADF; return -1; }
off_t _lseek(int fd, off_t pos, int whence) { errno = ESPIPE; return -1; }
ssize_t _read(int fd, void *buf, size_t n) { errno = EBADF; return -1; }
ssize_t _write(int fd, const void *buf, size_t n) { errno = EBADF; return -1; }
