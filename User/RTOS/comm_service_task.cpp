

extern "C" void Comm_Service_Task(void *argument)
{
    uint32_t wake_tick = osKernelGetTickCount();

    for(;;)
    {
        wake_tick += pdMS_TO_TICKS(5);
        osDelayUntil(wake_tick);
    }
}

