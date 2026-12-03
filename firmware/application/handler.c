/*
 * File: handler.c
 * Author: Ted Salmon <tass2001@gmail.com>
 * Description:
 *     Implement the logic to have the BC127 and IBus communicate
 */
#include "handler.h"
#include <string.h>
#include "mappings.h"
#include "handler/handler_bt.h"
#include "handler/handler_ibus.h"
#include "lib/bt/bt_common.h"
#include "lib/bt.h"
#include "lib/config.h"
#include "lib/event.h"
#include "lib/timer.h"
#include "lib/uart.h"
#include "ui/bmbt.h"
#include "ui/cd53.h"
#include "ui/mid.h"

static HandlerContext_t Context;

/**
 * HandlerInit()
 *     Description:
 *         Initialize our context and register all event listeners and
 *         scheduled tasks.
 *     Params:
 *         BT_t *bt - The Bluetooth module Object
 *         IBus_t *ibus - The IBus Object
 *     Returns:
 *         void
 */
void HandlerInit(BT_t *bt, IBus_t *ibus)
{
    Context.bt = bt;
    Context.ibus = ibus;
    uint32_t now = TimerGetMillis();
    Context.btDeviceConnRetries = 0;
    Context.btStartupIsRun = 0;
    Context.btSelectedDevice = 0;
    Context.volumeMode = HANDLER_VOLUME_MODE_NORMAL;
    Context.gtStatus = HANDLER_GT_STATUS_UNCHECKED;
    Context.monitorStatus = HANDLER_MONITOR_STATUS_UNSET;
    Context.uiMode = ConfigGetUIMode();
    Context.seekMode = HANDLER_CDC_SEEK_MODE_NONE;
    Context.lmDimmerChecksum = 0x00;
    Context.mflButtonStatus = HANDLER_MFL_STATUS_OFF;
    Context.telStatus = IBUS_TEL_STATUS_NONE;
    Context.telOnStatus = HANDLER_TEL_OFF;
    Context.btBootState = HANDLER_BT_BOOT_OK;
    memset(&Context.gmState, 0, sizeof(HandlerBodyModuleStatus_t));
    if (
        ConfigGetSetting(CONFIG_SETTING_COMFORT_MIRRORS) == CONFIG_SETTING_ON &&
        ConfigGetSetting(CONFIG_SETTING_COMFORT_MIRRORS_STATE) == CONFIG_SETTING_ON
    ) {
        Context.gmState.mirrorsFolded = 1;
    }
#ifdef ENABLE_COMFORT_SEAT
    if (
        ConfigGetSetting(CONFIG_SETTING_COMFORT_SEAT) == CONFIG_SETTING_ON &&
        ConfigGetSetting(CONFIG_SETTING_COMFORT_SEAT_STATE) == CONFIG_SETTING_ON
    ) {
        Context.gmState.seatUnlockPending = 1;
    }
#endif
    memset(&Context.lmState, 0, sizeof(HandlerLightControlStatus_t));
    Context.powerStatus = HANDLER_POWER_ON;
    Context.powerOffTicks = 0;
    Context.seatReturnTicks = 0;
    Context.seatHoldReleaseTicks = 0;
    Context.seatLastPos = 0;
    Context.vehicleSpeed = 0;
    Context.mirrorLastAction = 0;
    Context.gmLastRemoteKeyTime = 0;
    Context.seatLastAction = 0;
    Context.scanIntervals = 0;
    Context.lmLastIOStatus = 0;
    Context.cdChangerLastPoll = now;
    Context.cdChangerLastStatus = now;
    Context.pdcActive = 0;
    Context.lmLastStatusSet = 0;
    Context.radLastMessage = TimerGetMillis();
    EventRegisterCallback(
        UI_EVENT_CLOSE_CONNECTION,
        &HandlerUICloseConnection,
        &Context
    );
    EventRegisterCallback(
        UI_EVENT_INITIATE_CONNECTION,
        &HandlerUIInitiateConnection,
        &Context
    );
    TimerRegisterScheduledTask(
        &HandlerTimerPoweroff,
        &Context,
        HANDLER_INT_POWEROFF
    );
    HandlerBTInit(&Context);
    HandlerIBusInit(&Context);
    if (Context.uiMode == CONFIG_UI_CD53 ||
        Context.uiMode == CONFIG_UI_MIR ||
        Context.uiMode == CONFIG_UI_IRIS
    ) {
        CD53Init(bt, ibus);
    } else if (Context.uiMode == CONFIG_UI_BMBT) {
        BMBTInit(bt, ibus);
    } else if (Context.uiMode == CONFIG_UI_MID) {
        MIDInit(bt, ibus);
    } else if (Context.uiMode == CONFIG_UI_MID_BMBT) {
        MIDInit(bt, ibus);
        BMBTInit(bt, ibus);
    }
}

/**
 * HandlerUICloseConnection()
 *     Description:
 *         Close the active connection and dissociate ourselves from it
 *     Params:
 *         void *ctx - The context provided at registration
 *         unsigned char *tmp - Any event data
 *     Returns:
 *         void
 */
void HandlerUICloseConnection(void *ctx, unsigned char *data)
{
    HandlerContext_t *context = (HandlerContext_t *) ctx;
    context->btSelectedDevice = HANDLER_BT_SELECTED_DEVICE_NONE;
    // Reset the metadata so we don't display the wrong data
    BTClearMetadata(context->bt);
    // Clear the actively paired device
    BTClearActiveDevice(context->bt);
    // Close All connections
    BTCommandDisconnect(context->bt);
}

/**
 * HandlerUIInitiateConnection()
 *     Description:
 *         Handle the connection when a new device is selected in the UI
 *         Rather than doing any connecting here, we instead set the correct
 *         states so that the disconnection or scan event will
 *     Params:
 *         void *ctx - The context provided at registration
 *         unsigned char *tmp - Any event data
 *     Returns:
 *         void
 */
void HandlerUIInitiateConnection(void *ctx, unsigned char *deviceId)
{
    HandlerContext_t *context = (HandlerContext_t *) ctx;
    context->btStatus = HANDLER_BT_STATUS_CONNECTING;
    context->btSelectedDevice = (uint8_t) *deviceId;
    // Reset the metadata so we don't display the wrong data
    BTClearMetadata(context->bt);
    // Clear the actively paired device
    BTClearActiveDevice(context->bt);
    // Close All connections
    BTCommandDisconnect(context->bt);
}

/**
 * HandlerTimerPoweroff()
 *     Description:
 *         Track the time since the last I-Bus message and see if we need to
 *         power off.
 *     Params:
 *         void *ctx - The context provided at registration
 *     Returns:
 *         void
 */
void HandlerTimerPoweroff(void *ctx)
{
    HandlerContext_t *context = (HandlerContext_t *) ctx;
    if (ConfigGetSetting(CONFIG_SETTING_AUTO_POWEROFF) == CONFIG_SETTING_ON) {
        uint32_t lastRx = TimerGetMillis() - context->ibus->rxLastStamp;
        if (lastRx >= HANDLER_POWER_TIMEOUT_MILLIS) {
            if (context->powerStatus == HANDLER_POWER_ON) {
                // Destroy the UART module for IBus
                UARTDestroy(IBUS_UART_MODULE);
                TimerDelayMicroseconds(500);
                context->powerStatus = HANDLER_POWER_OFF;
                context->powerOffTicks = 0;
                // Disable the TH3122
                IBUS_EN = 0;
            } else {
                // Hold IBUS_EN low long enough for C21 (2.2uF) to discharge
                // through R8 (100k) + MPQ4420 EN (~500k) so the 5V regulator
                // actually shuts down.
                context->powerOffTicks++;
                if (context->powerOffTicks >= HANDLER_POWER_OFF_HOLD_TICKS) {
                    // Still powered (e.g. USB connected or regulator did not drop):
                    // Re-enable TH3122 and restore IBus UART so we never deadlock.
                    IBUS_EN = 1;
                    TimerDelayMicroseconds(2000);
                    IBUS_UART_TX_PIN_MODE = 0;
                    IBUS_UART_RX_PIN_MODE = 1;
                    context->ibus->uart = UARTInit(
                        IBUS_UART_MODULE,
                        IBUS_UART_RX_RPIN,
                        IBUS_UART_TX_RPIN,
                        IBUS_UART_RX_PRIORITY,
                        IBUS_UART_TX_PRIORITY,
                        UART_BAUD_9600,
                        UART_PARITY_EVEN
                    );
                    UARTAddModuleHandler(&context->ibus->uart);
                    context->ibus->rxBufferIdx = 0;
                    context->ibus->rxLastStamp = TimerGetMillis();
                    context->powerStatus = HANDLER_POWER_ON;
                    context->powerOffTicks = 0;
                }
            }
        }
    } else if (context->powerStatus == HANDLER_POWER_OFF) {
        IBUS_EN = 1;
        TimerDelayMicroseconds(2000);
        IBUS_UART_TX_PIN_MODE = 0;
        IBUS_UART_RX_PIN_MODE = 1;
        context->ibus->uart = UARTInit(
            IBUS_UART_MODULE,
            IBUS_UART_RX_RPIN,
            IBUS_UART_TX_RPIN,
            IBUS_UART_RX_PRIORITY,
            IBUS_UART_TX_PRIORITY,
            UART_BAUD_9600,
            UART_PARITY_EVEN
        );
        UARTAddModuleHandler(&context->ibus->uart);
        context->ibus->rxBufferIdx = 0;
        context->ibus->rxLastStamp = TimerGetMillis();
        context->powerStatus = HANDLER_POWER_ON;
        context->powerOffTicks = 0;
    }
}
