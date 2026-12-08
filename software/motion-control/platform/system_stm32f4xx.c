/*
 * Purpose: Provide minimal CMSIS system hooks required by the standalone test images.
 * Core Logic: Keep the vendor startup contract without adding clock or peripheral setup.
 * Hardware Interface: None; each test image configures its own registers.
 * Run/Verify: Linked automatically by CMake with every firmware target.
 */
void SystemInit(void)
{
}

void _init(void)
{
}
