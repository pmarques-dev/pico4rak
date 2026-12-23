#include <Arduino.h>
#include "RPi_Pico_TimerInterrupt.h"
#include <VectorXf.h>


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
static const float home_left_angle = radians(21 + 90);
static const float home_middle_angle = 0;
static const float home_right_angle = radians(-5);

// tool offset definition (can be set at runtime too by calling set_tool_offset)
static Vec3f tool_offset;

// -----------------------------------------------------------------------------
// stepper hardware pin abstractions

// positive == true means move in the positive angle direction (home = 0.0 rads)
static bool set_stepper_dir(int axis, bool positive)
{
	static int latest_dir[AXIS_COUNT] = { -1, -1, -1 };

	if (positive == latest_dir[axis])
		return false;
	latest_dir[axis] = positive;

	switch (axis) {
		case AXIS_LEFT: digitalWrite(PIN_DIR_L, !positive); break;
		case AXIS_MIDDLE: digitalWrite(PIN_DIR_M, !positive); break;
		case AXIS_RIGHT: digitalWrite(PIN_DIR_R, positive); break;  // right motor is reversed
	}
	return true;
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
struct arm_state_t {
	int step[AXIS_COUNT];
	Vec3f pos;
	Vec3f speed;
};
static arm_state_t arm_state;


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

// when we are moving we have one spline per cartesian axis
static spline_t splines[3];

// number of timer interrupts we already ran for this segment
static int dt_count;

// time advance per timer interrupt in [0..1] units, NOT seconds
static float move_dt;

// final speed of the segment in m/s to be used as the start speed of the next
// segment in the trajectory
static Vec3f end_speed;

// -----------------------------------------------------------------------------
//     trajectory buffer

// trajectory buffer definition: can store multiple target points that the robot
// should move to in order, hitting each point at its target speed

struct target_t {
	Vec3f point;	// 3D target coord
	Vec3f speed;	// 3D target speed vector at that position
	float time;	// time in seconds to get to the target point
};

// circular buffer to hold the next targets in the trajectory
static const int MAX_TARGETS = 256;
static target_t target_buffer[MAX_TARGETS];
static uint32_t tb_in;
static volatile uint32_t tb_out;

// waypoint one entry buffer
static Vec3f waypoint;
static float waypoint_time;

static int target_buffer_free_slots(void)
{
	int used = tb_in - tb_out;
	return MAX_TARGETS - used;
}

static bool internal_add_target_point(const target_t &t)
{
	if (target_buffer_free_slots() == 0)
		return false;
	target_buffer[tb_in & (MAX_TARGETS - 1)] = t;
	tb_in++;
	return true;
}

// waypoint / final point trajectory definition functions

// internal function to commit a waypoint when we have another point
static bool internal_commit_waypoint(const Vec3f &new_pt)
{
	// if there was no way point, the commit "succeeded"
	if (waypoint_time == 0.0)
		return true;

	// get the last commited point in the trajectory (may be the current
	// state if the robot arm is idle)
	target_t &prev_target = target_buffer[(tb_in - 1) & (MAX_TARGETS - 1)];

	// compute the average linear speed from that last point to the waypoint
	float linear_speed = waypoint.distance(prev_target.point) / waypoint_time;
	// and the direction from that last point to the next point (not the
	// waypoint), to use for the direction of the speed vector on the
	// waypoint
	Vec3f direction = (new_pt - prev_target.point).normalize();

	// compute the waypoint complete target structure
	target_t wp_target;
	wp_target.point = waypoint;
	wp_target.speed = direction * linear_speed;
	wp_target.time = waypoint_time;

	// add it to the trajectory
	if (internal_add_target_point(wp_target) == false)
		return false;

	// on success, mark the waypoint as empty now that it has been used
	waypoint_time = 0.0f;
	return true;
}

// add a waypoint in the trajectory. The speed vector at the waypoint is
// computed automatically to produce a smooth trajectory. If "final" is true,
// the speed is actually zero and the point is committed immediately
static bool add_waypoint(const Vec3f &pt, float time, bool final = false)
{
	if (internal_commit_waypoint(pt) == false)
		return false;

	if (!final) {
		waypoint = pt;
		waypoint_time = time;
		return true;
	}
	target_t t;
	t.point = pt;
	t.speed = Vec3f::zero();
	t.time = time;
	return internal_add_target_point(t);
}


// add a trajectory point while specifying both the target point and the speed
// at that target point
static bool add_target_point(const target_t &t)
{
	if (internal_commit_waypoint(t.point) == false)
		return false;
	return internal_add_target_point(t);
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

	// default to good conversion, until something bad happens
	ret.good = true;

	// compute the target position of the arm joint based on the point
	// passed and the tool offset vector (outputs theta, L, target_z)
	float R = sqrtf(sqr(pt3d.x) + sqr(pt3d.y));
	float phi = atan2f(pt3d.y, pt3d.x);

	float sR_ratio = tool_offset.y / R;
	saturate(sR_ratio, -1, 1, ret.good);
	float theta = phi + asinf(sR_ratio);

	float Rs_diff = sqr(R) - sqr(tool_offset.y);
	if (Rs_diff < 0) {
		Rs_diff = 0;
		ret.good = false;
	}
	float L = sqrtf(Rs_diff) - tool_offset.x;

	float target_z = pt3d.z - tool_offset.z;

	// now compute the IK for the joint position

	ret.t[AXIS_MIDDLE] = theta;

	float dz = sqrtf(sqr(L) + sqr(target_z));

	float cos_value = dz / (2 * arm_length);
	saturate(cos_value, -1.0, 1.0, ret.good);
	float i1 = acosf(cos_value);

	ret.t[AXIS_LEFT] = i1 + atan2f(target_z, L);
	saturate(ret.t[AXIS_LEFT], radians(-30), home_left_angle, ret.good);

	// measured to take between 1.26 and 1.43 us on a RP2350
	float joint_z, joint_d;
	sincosf(ret.t[AXIS_LEFT], &joint_z, &joint_d);
	joint_z *= arm_length;
	joint_d *= arm_length;

	ret.t[AXIS_RIGHT] = atan2(target_z - joint_z, L - joint_d);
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

	//ret.x = cm * d + tool_offset.x * cm - tool_offset.y * sm;
	ret.x = cm * (d + tool_offset.x) - tool_offset.y * sm;
	//ret.y = sm * d + tool_offset.x * sm + tool_offset.y * cm;
	ret.y = sm * (d + tool_offset.y) + tool_offset.x * sm;
	ret.z = (sl + sr) * arm_length + tool_offset.z;

	return ret;
}

static bool set_tool_offset(const Vec3f &new_offset)
{
	// make sure this is being called in STOP state
	if (current_state != STATE_STOP)
		return false;

	// get the axis angles before adjusting the tool size
	angle3_t cur_angles = IK(arm_state.pos);

	// set the tool offset
	tool_offset = new_offset;

	// get the new cartesian coordinates of the tool position to adjust the
	// current cartesian position
	arm_state.pos = DK(cur_angles);

	// also set the target position of the last trajectory point, so that
	// the functions that extend from that point are not confused
	target_buffer[(tb_in - 1) & (MAX_TARGETS - 1)].point = arm_state.pos;

	return true;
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
	for (int i = 0; i < 3; i++) {
		float p0 = arm_state.pos.data[i];
		float m0 = arm_state.speed.data[i] * tgt.time;
		float p1 = tgt.point.data[i];
		float m1 = tgt.speed.data[i] * tgt.time;

		splines[i].set(p0, m0, p1, m1);
	}

	// save the end speed in m/s to use later to update the state after
	// finishing this segment
	end_speed = tgt.speed;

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
	angle3_t home = { home_left_angle, home_middle_angle, home_right_angle };
	arm_state.pos = DK(home);
	arm_state.speed = Vec3f::zero();
	for (int i = 0; i < AXIS_COUNT; i++)
		arm_state.step[i] = home.t[i] * steps_per_radian;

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
		arm_state.speed = end_speed;

		// if the trajectory buffer is empty, then stop
		if (use_next_target_point() == false) {
			current_state = STATE_STOP;
			// when we stop, the speed will be forcibly zero. If it
			// wasn't already, then this is a "violent" stop.
			// Ideally the last target in a trajectory will set the
			// speed to zero smoothly
			arm_state.speed = Vec3f::zero();
			return;
		}
		// set "t" to zero now that we have a new spline
		t = 0;
	}

	// update each cartesian axis from the spline for the current time
	for (int i = 0; i < 3; i++)
		arm_state.pos.data[i] = splines[i].compute(t);

	// use inverse kinematics to determine the current angles
	angle3_t cur_angle = IK(arm_state.pos);

	for (int i = 0; i < AXIS_COUNT; i++) {
		// convert to integer step position
		int wanted_step = roundf(cur_angle.t[i] * steps_per_radian);

		// update direction pins first, as the dir pins need to be set
		// 200ns before the step pins
		if (wanted_step > arm_state.step[i]) {
			step[i] = 1;
		} else if (wanted_step < arm_state.step[i]) {
			step[i] = -1;
		}
	}

	// update the interrupt count
	dt_count++;
}


static bool timer_handler(struct repeating_timer *dummy)
{
	// set a debug pin to debug the time spent in the interrupt routine
	digitalWrite(PIN_HEADER_27, 1);

	// array that stores the steps computed by the state handling code
	int step[AXIS_COUNT] = {};

	// avoid compiler warning
	(void) dummy;

	// start by setting all step pins to zero to possibly end a step pulse
	// that may have been started on a previous call
	for (int i = 0; i < AXIS_COUNT; i++)
		write_step_pin(i, 0);

	// run the appropriate code for each state
	switch (current_state) {
		case STATE_STOP: handle_stop_state(step); break;
		case STATE_HOMING: handle_homing_state(step); break;
		case STATE_MOVING: handle_moving_state(step); break;
	}

	// set the dir pins and update the step counts
	bool need_pause = false;
	for (int i = 0; i < AXIS_COUNT; i++) {
		if (step[i] == 0)
			continue;
		// we only need to pause before sending a step pulse if the
		// direction actually changed, which it doesn't most of the time
		need_pause |= set_stepper_dir(i, step[i] > 0);
		arm_state.step[i] += step[i];
	}

	// make sure dir pins are set at least 200ns before the step pins if
	// some direction changed
	if (need_pause)
		busy_wait_us_32(1);

	// step the axis that need stepping
	for (int i = 0; i < AXIS_COUNT; i++)
		if (step[i] != 0)
			write_step_pin(i, 1);

	// clear debug pin
	digitalWrite(PIN_HEADER_27, 0);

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


static void wait_for_stop(void)
{
	while (current_state != STATE_STOP)
		;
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
	add_target_point({DK({{ home_left_angle, home_middle_angle, home_right_angle }}), Vec3f::zero(), 0.1f});

	// the robot needs to stop before we can set the tool offset
	wait_for_stop();
	set_tool_offset(Vec3f(0.02f, 0.0f, -0.0725f));

	// go to an initial target position
	//add_target_point({Vec3f(0.15f, 0.0f, -0.05f), Vec3f::zero(), 2.0f});
	add_target_point({Vec3f(0.12f, -0.05f, -0.09f), Vec3f::zero(), 3.0f});
}


void loop(void)
{
	static int count = 0;

	// if there is space in the buffer, add targets to move the arm up and
	// down by 10 cm, parallel to the Z axis in cartesian space
	//if (target_buffer_free_slots() >= 3 && count < 5) {
	//	count++;
	//	add_target_point({Vec3f(0.15f, 0.0f, 0.10f), Vec3f::zero(), 2.0f});
	//	add_target_point({Vec3f(0.15f, 0.0f, -0.05f), Vec3f::zero(), 2.0f});
	//}

	// if there is space in the buffer, add waypoints to move the arm in a
	// circle on the Y/Z axis (constant X), stopping at 6 o'clock
	//if (target_buffer_free_slots() >= 38 && count < 5) {
	//	count++;
	//	for (int i = 0; i < 36; i++) {
	//		float c, s, angle = radians((i + 1 - 9) * 10);
	//		sincosf(angle, &s, &c);
	//		add_waypoint(Vec3f(0.15f, c * 0.075f, s * 0.075f + 0.025f), 0.1, i == 35);
	//	}
	//}

	// do a square in the air, either with all corners being final waypoints
	// (go to zero speed and precisely stop there) or just being normal
	// waypoints (the arm passes through there but an angle that smooths the
	// trajectory)
	//if (target_buffer_free_slots() >= 8 && count < 10) {
	//	count++;

	//	bool all_final = count & 1;
	//	add_waypoint(Vec3f(0.15f, 0.075f, -0.05f), 0.5, all_final);
	//	add_waypoint(Vec3f(0.15f, 0.075f, 0.1f), 1.0, all_final);
	//	add_waypoint(Vec3f(0.15f, -0.075f, 0.1f), 1.0, all_final);
	//	add_waypoint(Vec3f(0.15f, -0.075f, -0.05f), 1.0, all_final);
	//	add_waypoint(Vec3f(0.15f, 0.0f, -0.05f), 0.6, true);

	//	// just do a 2 second pause at the same spot
	//	add_waypoint(Vec3f(0.15f, 0.0f, -0.05f), 2.0, true);
	//}

	if (target_buffer_free_slots() >= 8 && count < 10) {
		count++;

		bool precise = true;
		add_waypoint(Vec3f(0.12f, 0.05f, -0.09f), 0.5, precise);
		add_waypoint(Vec3f(0.22f, 0.05f, -0.09f), 0.5, precise);
		add_waypoint(Vec3f(0.22f, -0.05f, -0.09f), 0.5, precise);
		add_waypoint(Vec3f(0.12f, -0.05f, -0.09f), 0.5, true);

		// just do a 2 second pause at the same spot
		add_waypoint(Vec3f(0.12f, -0.05f, -0.09f), 2.0, true);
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
