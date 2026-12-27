#include "ShMem.h"
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>


int openCat(char* name)
{
    int shmem_fd = shm_open(name, O_CREAT|O_RDWR,0666);
    return shmem_fd;
}

int closeCat(int catDescriptor)
{
    int val = close(catDescriptor);
    return val;
}