"""
Parts that show the state of a drive: the status LED and the record count.
"""

#: blink rates of the status LED: on, off, and per drive mode
LED_ON = -1
LED_OFF = 0
MODE_BLINK_RATES = {'user': 1, 'local_angle': 0.5, 'local': 0.1}
MODEL_RELOADED_BLINK_RATE = 0.1
NO_ALERT = 0
NO_ALERT_COLOR = (0, 0, 0)
RECORDS_PRINT_INTERVAL = 10


class LedConditionLogic:
    """
    Gives the blink rate and the color of the status LED from the state of
    the car: the localizer's location, a reloaded model, a record count
    alert, the behavior state, recording and the drive mode, in this order
    of priority.  A blink rate of 0 is off, -1 is on, a positive rate is
    the blink period in seconds.
    """
    def __init__(self, led_color, model_reloaded_color, alert_blink_rate,
                 behavior_colors, loc_colors, model_type=None) -> None:
        """
        :param led_color:            (r, g, b) of the LED normally
        :param model_reloaded_color: (r, g, b) when the model file changed
        :param alert_blink_rate:     blink rate of a record count alert
        :param behavior_colors:      (r, g, b) per behavior state
        :param loc_colors:           (r, g, b) per localizer location
        :param model_type:           the pilot model type; the behavior
                                     colors show only for 'behavior'
        """
        self.led_color = tuple(led_color)
        self.model_reloaded_color = tuple(model_reloaded_color)
        self.alert_blink_rate = alert_blink_rate
        self.behavior_colors = behavior_colors
        self.loc_colors = loc_colors
        self.model_type = model_type

    def run(self, mode, recording, recording_alert, behavior_state,
            model_file_changed, track_loc):
        """
        :return: tuple of (blink rate, (r, g, b))
        """
        if track_loc is not None:
            return LED_ON, tuple(self.loc_colors[track_loc])
        if model_file_changed:
            return MODEL_RELOADED_BLINK_RATE, self.model_reloaded_color
        if recording_alert:
            return self.alert_blink_rate, tuple(recording_alert)
        if behavior_state is not None and self.model_type == 'behavior':
            return LED_ON, tuple(self.behavior_colors[behavior_state])
        if recording:
            return LED_ON, self.led_color
        return MODE_BLINK_RATES.get(mode, LED_OFF), self.led_color


def record_alert_color(num_records, alert_colors):
    """
    The alert color for a record count: the color of the highest count in
    alert_colors that num_records reached.

    :param num_records:  the number of records
    :param alert_colors: list of (count, (r, g, b)), ascending by count
    """
    color = NO_ALERT_COLOR
    for count, count_color in alert_colors:
        if num_records >= count:
            color = count_color
    return color


class RecordTracker:
    """
    Prints the record count every 10 records and gives an alert color for
    a while after each alert_count records, which the status LED shows.
    The show_count input asks for the alert now.
    """
    def __init__(self, alert_count, alert_cycles, alert_colors) -> None:
        """
        :param alert_count:  alert after every this many records
        :param alert_cycles: loops an alert lasts, per alert_count records
        :param alert_colors: list of (count, (r, g, b)), ascending by count
        """
        self.alert_count = alert_count
        self.alert_cycles = alert_cycles
        self.alert_colors = alert_colors
        self.last_num_rec_print = 0
        self.dur_alert = 0
        self.force_alert = 0

    def run(self, num_records, show_count=None):
        """
        :param num_records: the number of records in the tub
        :param show_count:  true to show the count now
        :return: the alert color, or 0 for no alert
        """
        if show_count:
            self.last_num_rec_print = 0
            self.force_alert = 1
        if num_records is None:
            return NO_ALERT
        self._track(num_records)
        if self.dur_alert > 0:
            self.dur_alert -= 1
        if self.dur_alert != 0:
            return record_alert_color(num_records, self.alert_colors)
        return NO_ALERT

    def _track(self, num_records):
        """ Print the count and start an alert when the count changed. """
        if self.last_num_rec_print == num_records and not self.force_alert:
            return
        self.last_num_rec_print = num_records
        if num_records % RECORDS_PRINT_INTERVAL == 0:
            print("recorded", num_records, "records")
        if num_records % self.alert_count == 0 or self.force_alert:
            self.dur_alert = \
                num_records // self.alert_count * self.alert_cycles
            self.force_alert = 0
