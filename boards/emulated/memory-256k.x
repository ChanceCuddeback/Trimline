/* The board has 4 MB of each. This much RAM is typical for the larger chips of flight controllers. */
MEMORY
{
  FLASH : ORIGIN = 0x00000000, LENGTH = 1M
  RAM   : ORIGIN = 0x20000000, LENGTH = 256K
}
