#===================== Integration tests configuration ========================#
# Integration tests of Crs module on target (STM32C071 board). Registered in module
# CMakeLists.txt by IntegrationTesting_AddPath() and created by
# IntegrationTesting_Generate() in "IntegrationTest" build
# (see EmBi_Platform/CMake/IntegrationTesting/README.md).
#
# The test set is independent - target interface (entry point, initialization,
# fault handlers, system reset) is implemented by ItTarget_Crs.c and
# all libraries of the firmware are listed here.

# StartUp calls BspMain() - the entry point of the test firmware is provided by
# the test set (BspMain.h, ItTarget_Crs.c)
if(NOT TARGET BspMain_Lib)
    add_library(BspMain_Lib INTERFACE)
    target_include_directories(BspMain_Lib INTERFACE ${CMAKE_CURRENT_SOURCE_DIR})
endif()

# The same test source on every device line: the tests that need the CRS peripheral are ignored
# on the lines without it, where the "not available" tests of ItTest_Crs.c run instead.
# Time base of the tests: SysTick (RCC module interval, handler by the NVIC module),
# Cortex-M0+ has no DWT cycle counter and no timer is needed.
IntegrationTesting_Add_Test(
    NAME            Crs
    TEST_SOURCE     ItTest_Crs.c
    SOURCES         ItTarget_Crs.c      # Target interface of the test set
    LINK_LIBS       StartUp_Lib         # Startup code (calls BspMain)
                    Nvic_Lib            # Fault handlers, system reset (ItTarget), SysTick handler
                    Crs_Lib             # Module under test
                    Rcc_Lib             # Oscillators, SysTick interval of the reference time base
                    Gpio_Lib            # Read-back of the CRS_SYNC pin
    TIMEOUT         60
)
