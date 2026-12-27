#include <stdio.h>
#include <stdlib.h>
#include "ShMem.h"

int main(int argc, char** argv)
{
    int a = argc; char* b = *argv;
    int THE_CAT = openCat("RDTE SHMEM");
    printf("SHMEM OPEN");
    if(system("ls -lh /dev/shm") != 0)
        printf( "ls failed\n");
    closeCat(THE_CAT);
    printf("SHMEM CLOSED");

}