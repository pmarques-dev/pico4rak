#include <Arduino.h>
#include "RPi_Pico_TimerInterrupt.h"
#include <VectorXf.h>


//TODO:
// x - move homing to interrupt:
//    x - home both LEFT and RIGHT simultaneously
//    x - home MIDDLE after that
// x - change the axis angles to follow cartesian right hand rotation directions
//   x - change directions appropriately
//   x - change the zero reference to be the horizontal angle (the homing position will be some calibrated angle)
//   x - check the direction of the middle axis
// - fix speed in the add target IK version
// - publish on github



// main timer function frequency. Must produce a period that is an integer
// number of micro-seconds, e.g., 20'000 is fine (50us) but 30'000 is not
// (33.333us)
#define INTERRUPT_FREQ	25'000

// pin definitions
enum {
	PIN_EN		= 20,
	PIN_MS1		= 14,
	PIN_MS2		= 13,
	PIN_MS3		= 15,

	PIN_DIR_L	= 2,
	PIN_STEP_L	= 3,
	PIN_DIR_M	= 4,
	PIN_STEP_M	= 5,
	PIN_DIR_R	= 0,
	PIN_STEP_R	= 1,
	PIN_BUZZER	= 7,
	PIN_LED_WHEEL	= 6,

	PIN_SENS_L	= 21,
	PIN_SENS_M	= 12,
	PIN_SENS_R	= 22,

	PIN_SERVO1	= 11,
	PIN_SERVO2	= 10,
	PIN_SERVO3	= 9,
	PIN_SERVO4	= 8,
	PIN_SERVO5	= 28,

	PIN_HEADER_19	= 19,
	PIN_HEADER_18	= 18,
	PIN_HEADER_17	= 17,
	PIN_HEADER_16	= 16,
	PIN_HEADER_26	= 26,
	PIN_HEADER_27	= 27,
};

// running states
enum robot_state_t {
	STATE_STOP,
	STATE_HOMING,
	STATE_MOVING,
};

// axis indices
enum {
	AXIS_LEFT = 0,
	AXIS_MIDDLE = 1,
	AXIS_RIGHT = 2,
	AXIS_COUNT
};

// constants that depend on the hardware and driver configuration
#define MICROSTEPS 16
static const float steps_per_radian = (6 * 200 * MICROSTEPS) / (2 * M_PI);

// define approximate homing trajectory speed in rad/s. This is then quantized
// into an integer number of timer interrupts per step
static const float homing_speed = 0.5;

// interrupts per step that produces the desired homing speed
static const int homing_ints_per_step = (INTERRUPT_FREQ / (steps_per_radian * homing_speed)) + 0.5;

// homing angles in radians
static const float home_left_angle = radians(24 + 90);
static const float home_middle_angle = 0;
static const float home_right_angle = radians(10);

// -----------------------------------------------------------------------------
// stepper hardware pin abstractions

// positive == true means move in the positive angle direction (home = 0.0 rads)
static void set_stepper_dir(int axis, bool positive)
{
	switch (axis) {
	case AXIS_LEFT: digitalWrite(PIN_DIR_L, !positive); break;
	case AXIS_MIDDLE: digitalWrite(PIN_DIR_M, !positive); break;
	case AXIS_RIGHT: digitalWrite(PIN_DIR_R, positive); break;  // right motor is reversed
	}
}

static void write_step_pin(int axis, int value)
{
	switch (axis) {
	case AXIS_LEFT: digitalWrite(PIN_STEP_L, value); break;
	case AXIS_MIDDLE: digitalWrite(PIN_STEP_M, value); break;
	case AXIS_RIGHT: digitalWrite(PIN_STEP_R, value); break;
	}
}

// returns true when the pin is in front of the sensor
static bool get_home_pin_state(int axis)
{
	switch (axis) {
	case AXIS_LEFT: return digitalRead(PIN_SENS_L);
	case AXIS_MIDDLE: return digitalRead(PIN_SENS_M);
	case AXIS_RIGHT: return digitalRead(PIN_SENS_R);
	}
	return false;
}

static void stepper_enable(bool enable)
{
	// the pin is reverse
	digitalWrite(PIN_EN, !enable);
}


// -----------------------------------------------------------------------------
//     current state

// structure to store all the axis states. It's guaranteed to be up to date when
// it reaches a target ("step" and "angle" are continuously updated, though)
struct axis_state_t {
	int step;
	float angle;
	float speed;
};
static axis_state_t axis_states[AXIS_COUNT];

// high level state
static volatile robot_state_t current_state = STATE_STOP;


// data used for HOMING state (initialized when entering HOMING state)

struct homing_substate_t {
	// 0: moving away from sensor mark (if it happens to start over the sensor mark)
	// 1: moving towards the sensor mark
	// 2: counting steps to cross sensor mark into sensor count
	// 3: moving backwards for half a sensor count, using step_count
	// 4: done, axis is now in home position
	int phase;
	int sensor_count;
	int step_count;

	bool is_done(void) {
		return phase == 4;
	}

	void reset(void) {
		phase = 0;
		sensor_count = 0;
		step_count = 0;
	}

	// called every "homing_ints_per_step" interrupts to get the direction
	// of the next step (or 0 to not step)
	int get_step(int axis) {
		int ret = 0, start_phase = phase;
		switch (phase) {
			case 0:
				// move forward until getting out of the marker
				ret = -1;
				if (!get_home_pin_state(axis)) {
					// give a little slack to avoid spurious
					// signals to trigger a state change
					step_count++;
					if (step_count > 20)
						phase = 1;
				}
				break;
			case 1:
				ret = 1;
				if (get_home_pin_state(axis))
					phase = 2;
				break;
			case 2:
				ret = 1;
				sensor_count++;
				if (!get_home_pin_state(axis)) {
					if (sensor_count > 20)
						phase = 3;
				}
				break;
			case 3:
				ret = -1;
				step_count++;
				if (step_count >= sensor_count / 2)
					phase = 4;
				break;
			case 4:
				return 0;
		}
		if (start_phase != phase) {
			step_count = 0;
			ret = 0;
		}
		return ret;
	}
};
static homing_substate_t hs_axis[AXIS_COUNT];

// data used for MOVING state (set when entering moving state or entering a new
// trajectory point)

class spline_t {
public:
	float a, b, c, d;

	float compute(float t) {
		return ((a * t + b) * t + c) * t + d;
	}

	void set(float p0, float m0, float p1, float m1) {
		a = 2 * p0 + m0 - 2 * p1 + m1;
		b = -3 * p0 - 2 * m0 + 3 * p1 - m1;
		c = m0;
		d = p0;
	}
};

// when we are moving we have one spline per axis
static spline_t splines[AXIS_COUNT];
// number of timer interrupts we already ran for this segment
static int dt_count;
// time advance per timer interrupt in [0..1] units, NOT seconds
static float move_dt;
// final speed of the segment in rad/s to be used as the start speed of the next
// segment in the trajectory
static float end_speed[AXIS_COUNT];

// -----------------------------------------------------------------------------
//     trajectory buffer

// trajectory midpoint definition. These structures can be used to both set a
// new point and stored already parsed information for the interrupt routine

struct target_single_t {
	float angle;	// target angle in radians
	float speed;	// target speed in rad/s
};
struct target_t {
	target_single_t axis[AXIS_COUNT];  // per axis targets
	float time;	// time in seconds to get to the target point
};

// circular buffer to hold the next targets in the trajectory
static const int MAX_TARGETS = 64;
static target_t target_buffer[MAX_TARGETS];
static uint32_t tb_in;
static volatile uint32_t tb_out;

static int target_buffer_free_slots(void)
{
	int used = tb_in - tb_out;
	return MAX_TARGETS - used;
}

static void add_target_point(const target_t &t)
{
	if (target_buffer_free_slots() == 0)
		return;
	target_buffer[tb_in & (MAX_TARGETS - 1)] = t;
	tb_in++;
}




// -----------------------------------------------------------------------------
//     direct / inverse kinematics conversions

struct angle3_t { float t[AXIS_COUNT]; bool good; };

static float sqr(float x)
{
	return x * x;
}

static void saturate(float &value, float min, float max, bool &good)
{
	if (value > max) {
		value = max;
		good = false;
	} else if (value < min) {
		value = min;
		good = false;
	}
}

const float arm_length = 0.15;

static angle3_t IK(const Vec3f &pt3d)
{
	angle3_t ret;

	ret.good = true;

	ret.t[AXIS_MIDDLE] = atan2f(pt3d.y, pt3d.x);

	float d = sqrtf(sqr(pt3d.x) + sqr(pt3d.y));
	float dz = sqrtf(sqr(d) + sqr(pt3d.z));

	float angle_pt3d = atan2f(pt3d.z, d);

	float cos_value = dz / (2 * arm_length);
	saturate(cos_value, -1.0, 1.0, ret.good);
	float i1 = acosf(cos_value);

	ret.t[AXIS_LEFT] = i1 + angle_pt3d;
	saturate(ret.t[AXIS_LEFT], radians(-30), home_left_angle, ret.good);

#if 0
	cos_value = (2 * sqr(arm_length) - sqr(dz)) / (2 * sqr(arm_length));
	saturate(cos_value, -1.0, 1.0, ret.good);
	i1 = acosf(cos_value);
	ret.t[AXIS_RIGHT] = i1 + ret.t[AXIS_LEFT] - M_PI;
#else
	float joint_z = sin(ret.t[AXIS_LEFT]) * arm_length;
	float joint_d = cos(ret.t[AXIS_LEFT]) * arm_length;

	ret.t[AXIS_RIGHT] = atan2(pt3d.z - joint_z, d - joint_d);
#endif
	saturate(ret.t[AXIS_RIGHT], ret.t[AXIS_LEFT] - (home_left_angle + radians(45)), home_right_angle, ret.good);

	return ret;
}

static Vec3f DK(const angle3_t &angle3)
{
	float sl, cl, sr, cr, sm, cm;
	Vec3f ret;

	sincosf(angle3.t[AXIS_LEFT], &sl, &cl);
	sincosf(angle3.t[AXIS_MIDDLE], &sm, &cm);
	sincosf(angle3.t[AXIS_RIGHT], &sr, &cr);

	float d = (cl + cr) * arm_length;

	ret.x = cm * d;
	ret.y = sm * d;
	ret.z = (sl + sr) * arm_length;

	return ret;
}



// -----------------------------------------------------------------------------


// timer interrupt that controls the stepper motors
static RPI_PICO_Timer ITimer1(1);

static bool use_next_target_point(void)
{
	// return false if there are no more target points
	if (tb_in == tb_out)
		return false;

	// get a reference to the point we are moving to
	target_t &tgt = target_buffer[tb_out & (MAX_TARGETS - 1)];

	// update all the splines for this next trajectory, starting at the
	// current state and finishing at the target point
	for (int i = 0; i < AXIS_COUNT; i++) {
		float p0 = axis_states[i].angle;
		float m0 = axis_states[i].speed * tgt.time;
		float p1 = tgt.axis[i].angle;
		float m1 = tgt.axis[i].speed * tgt.time;

		splines[i].set(p0, m0, p1, m1);

		// save the end speed in rad/s to use later to update the state
		// after finishing this segment
		end_speed[i] = tgt.axis[i].speed;
	}
	// update the timing variables
	dt_count = 0;
	move_dt = (1.0 / INTERRUPT_FREQ) / tgt.time;

	// move to the next entry after consuming this one
	tb_out = tb_out + 1;

	return true;
}


static void handle_stop_state(int *step)
{
	// if the state is stop, we need to check if there are new trajectory
	// targets to start moving
	if (use_next_target_point() == true)
		current_state = STATE_MOVING;
}

static void handle_homing_state(int *step)
{
	// we actually only want to produce a step every "homing_ints_per_step"
	// interrupt counts
	static int divider = 0;

	divider++;
	if (divider < homing_ints_per_step)
		return;
	divider = 0;

	// if both left and right axis are already homed, home the middle axis
	if (hs_axis[AXIS_LEFT].is_done() && hs_axis[AXIS_RIGHT].is_done()) {
		step[AXIS_MIDDLE] = hs_axis[AXIS_MIDDLE].get_step(AXIS_MIDDLE);
		if (!hs_axis[AXIS_MIDDLE].is_done())
			return;
	} else {
		step[AXIS_LEFT] = hs_axis[AXIS_LEFT].get_step(AXIS_LEFT);
		step[AXIS_RIGHT] = hs_axis[AXIS_RIGHT].get_step(AXIS_RIGHT);
		return;
	}

	// at the end of the homing sequence set current angle to their home
	// values on all axis and set the step count accordingly
	axis_states[AXIS_LEFT].angle = home_left_angle;
	axis_states[AXIS_MIDDLE].angle = home_middle_angle;
	axis_states[AXIS_RIGHT].angle = home_right_angle;

	for (int i = 0; i < AXIS_COUNT; i++) {
		axis_states[i].step = axis_states[i].angle * steps_per_radian;
		axis_states[i].speed = 0;
	}

	// set the state to stop after homing. If there are trajectory points,
	// it will change to moving in the next interrupt
	current_state = STATE_STOP;
}

static void handle_moving_state(int *step)
{
	// compute the current "t" in the current spline
	float t = move_dt * dt_count;

	// if we have finished, update the current state and move to the next
	// target point if there is one
	if (t > 1.0) {
		for (int i = 0; i < AXIS_COUNT; i++)
			axis_states[i].speed = end_speed[i];

		// if the trajectory buffer is empty, then stop
		if (use_next_target_point() == false) {
			current_state = STATE_STOP;
			// when we stop, the speed will be forcibly zero. If it
			// wasn't already, then this is a "violent" stop.
			// Ideally the last target in a trajectory will set the
			// speed to zero smoothly
			for (int i = 0; i < AXIS_COUNT; i++)
				axis_states[i].speed = 0.0;
			return;
		}
		// set "t" to zero now that we have a new spline
		t = 0;
	}

	// update each axis
	for (int i = 0; i < AXIS_COUNT; i++) {
		// compute the spline position for the current time
		axis_states[i].angle = splines[i].compute(t);

		// convert to integer step position
		int wanted_step = round(axis_states[i].angle * steps_per_radian);

		// update direction pins first, as the dir pins need to be set
		// 200ns before the step pins
		if (wanted_step > axis_states[i].step) {
			step[i] = 1;
		} else if (wanted_step < axis_states[i].step) {
			step[i] = -1;
		}
	}

	// update the interrupt count
	dt_count++;
}


static bool timer_handler(struct repeating_timer *dummy)
{
	// array that stores the steps computed by the state handling code
	int step[AXIS_COUNT];

	// avoid compiler warning
	(void) dummy;

	// debug the time spent in interrupt function by toggling a pin on enter
	// and exit
	class dummy_t {
	public:
		dummy_t() { digitalWrite(PIN_HEADER_27, 1); }
		~dummy_t() { digitalWrite(PIN_HEADER_27, 0); }
	};
	dummy_t dummy_pin;

	// start by setting all step pins to zero to end a step pulse that may
	// have been started on a previous call
	for (int i = 0; i < AXIS_COUNT; i++)
		write_step_pin(i, 0);

	// set all steps to zero by default so that state handlers only have to
	// set the step if they want to move
	memset(step, 0, AXIS_COUNT * sizeof(step[0]));

	// run the appropriate code for each state
	switch (current_state) {
		case STATE_STOP: handle_stop_state(step); break;
		case STATE_HOMING: handle_homing_state(step); break;
		case STATE_MOVING: handle_moving_state(step); break;
	}

	// whether we are stopped or moving, the drivers must be enabled to hold
	// the position (unless we create a "relaxed" state)
	stepper_enable(true);

	// set the dir pins and update the step counts
	for (int i = 0; i < AXIS_COUNT; i++) {
		if (step[i] != 0) {
			set_stepper_dir(i, step[i] > 0);
			axis_states[i].step += step[i];
		}
	}

	// if there are no pins that need stepping, we don't have to run the
	// stepping code
	if (step[AXIS_LEFT] != 0 || step[AXIS_MIDDLE] != 0 || step[AXIS_RIGHT] != 0) {
		// make sure direction pins are set at least 200ns before the
		// step
		busy_wait_us_32(1);

		// step axis that need stepping
		for (int i = 0; i < AXIS_COUNT; i++)
			if (step[i] != 0)
				write_step_pin(i, 1);
	}

	return true;
}


static void home_all(void)
{
	// reset homing states for all axis
	for (homing_substate_t &hs: hs_axis)
		hs.reset();

	// change the current state to "homing" so that the interrupt control
	// routine does not interfere with the homing sequence
	current_state = STATE_HOMING;
}


static void add_target_point_IK(const Vec3f &target, float speed)
{
	target_t &tgt = target_buffer[(tb_in - 1) & (MAX_TARGETS - 1)];

	angle3_t last_angle = {{ tgt.axis[0].angle, tgt.axis[1].angle, tgt.axis[2].angle }};
	Vec3f start = DK(last_angle);

	float time = target.distance(start) / speed;

	angle3_t ang_tgt = IK(target);

	target_t new_target;
	new_target.time = time;
	for (int i = 0; i < AXIS_COUNT; i++) {
		new_target.axis[i].angle = ang_tgt.t[i];
		new_target.axis[i].speed = (ang_tgt.t[i] - tgt.axis[i].angle) / time;
	}

	add_target_point(new_target);
}


void setup(void)
{
	Serial.begin(115200);

	// use pin header 27 as a debug pin
	pinMode(PIN_HEADER_27, OUTPUT);

	// start with the drivers disabled
	pinMode(PIN_EN, OUTPUT);
	digitalWrite(PIN_EN, 1);

	// use maximum micro-stepping (1/16 on the original driver)
	pinMode(PIN_MS1, OUTPUT);
	pinMode(PIN_MS2, OUTPUT);
	pinMode(PIN_MS3, OUTPUT);
	#if (MICROSTEPS == 16)
	digitalWrite(PIN_MS1, 1);
	digitalWrite(PIN_MS2, 1);
	digitalWrite(PIN_MS3, 1);
	#else
	#error must change MS pin configuration for different microstep values
	#endif

	// set the drive control pins as outputs
	pinMode(PIN_DIR_L, OUTPUT);
	pinMode(PIN_STEP_L, OUTPUT);
	pinMode(PIN_DIR_M, OUTPUT);
	pinMode(PIN_STEP_M, OUTPUT);
	pinMode(PIN_DIR_R, OUTPUT);
	pinMode(PIN_STEP_R, OUTPUT);

	// set the LED wheel pin as output
	pinMode(PIN_LED_WHEEL, OUTPUT);

	// make sure the sensor pins are inputs
	pinMode(PIN_SENS_L, INPUT);
	pinMode(PIN_SENS_M, INPUT);
	pinMode(PIN_SENS_R, INPUT);

	// initialize the buzzer
	pinMode(PIN_BUZZER, OUTPUT);
	digitalWrite(PIN_BUZZER, 0);

	// start timer interrupt
	if (ITimer1.attachInterruptInterval(1'000'000 / INTERRUPT_FREQ, timer_handler) == 0)
		Serial.println("Can't set ITimer1. Select another freq. or timer");

	// make sure the drives are enabled
	stepper_enable(true);

	// home all axis
	home_all();

	// add a target to the buffer so that we always have a last target
	// position to use to construct trajectories
	add_target_point((target_t) {{{home_left_angle, 0}, {home_middle_angle, 0}, {home_right_angle, 0}}, 0.001});

	// go to an initial target position

	// move left axis to 0.5 radians in 2 seconds (end with zero speed).
	// Also move the horizontal axis to 0.1 radians to make it easier to
	// home later
	//add_target_point((target_t) {{{0.5, 0}, {0.3, 0}, {0.3, 0}}, 2});
	add_target_point_IK(Vec3f(0.15, 0, 0), 0.05);
}


void loop(void)
{
	// if there is space in the buffer, add targets to move the left axis
	// between 0.5 and 0.25 radians, setting the speed to zero at each end
	if (target_buffer_free_slots() >= 41) {
		//for (int i = 0; i < 20; i++)
		//	add_target_point_IK((pt3d_t) { 0.15f, 0, 0.005f * (i+1) }, (i == 19) ? 0.0f : 0.05f);
		//for (int i = 0; i < 20; i++)
		//	add_target_point_IK((pt3d_t) { 0.15f, 0, 0.1f - 0.005f * (i+1) }, (i == 19) ? 0.0f : 0.05f);
		for (int i = 0; i < 20; i++)
			add_target_point_IK(Vec3f(0.15f, 0, 0.005f * i), 0.05f);
		for (int i = 0; i < 20; i++)
			add_target_point_IK(Vec3f(0.15f, 0, 0.1f - 0.005f * i), 0.05f);
	}

	static u32_t last;
	u32_t now;

	now = time_us_32();
	if (now - last > 20'000) {
		last = now;
		Serial.printf("state %d, in %d, out %d\n", current_state, tb_in, tb_out);
		//Serial.printf("%d %d %d\n", hs_axis[0].phase, hs_axis[1].phase, hs_axis[2].phase);
	}
}
