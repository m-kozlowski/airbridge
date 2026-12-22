#include "task_coordination.h"

#include "airsense_state.h"
#include "edf_report.h"
#include "sd_storage.h"
#include "wifi_setup.h"

#include <Arduino.h>

TaskCoordination::Conditions TaskCoordination::conditions(ReportActivity reports) {
    const auto network = WiFiSetup::station();
    return {AirSenseState::device_standby(), SdStorage::local_access_allowed(),
            network.address != 0, SdStorage::waiting_for_readers(), SdStorage::mounted(),
            runtime.activity(reports), network.address ? uint32_t(millis() - network.since_ms) : 0,
            network.generation};
}

TaskCoordination::Conditions TaskCoordination::scheduling() {
    return conditions(EdfReport::activity());
}
