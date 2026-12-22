#include "main.h"
#include "shared_main.h"

int main(void)
{
  if (mx_system_init() != SYSTEM_OK) return -1;

  shared_main();
}
