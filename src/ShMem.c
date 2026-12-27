#include "ShMem.h"
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>


int openCat()
{
    int shmem_fd = shm_open("RDTE_SHMEM1", O_CREAT|O_RDWR,0666);
    int CAT_SIZE_MB = 250;
    ftruncate(shmem_fd, CAT_SIZE_MB*1000*1000);
    return shmem_fd;
}

int closeCat()
{
    int val = shm_unlink("/RDTE_SHMEM1");
    return val;
}