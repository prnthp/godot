class_name StatisticsPanel
extends PanelContainer
## Shows how fast the simulation runs, like the overlay in SuperDex Studio.

## Rates are averages over this many seconds.
const WINDOW := 1.0
const SLOW_COLOR := Color(1.0, 0.62, 0.25)

## Set by [Example].
var debugger: SuperdexDebugger3D
var substeps := 1

## When each of the last frames was, in seconds, and how many steps were simulated until then.
var _times: PackedFloat64Array
var _steps: PackedInt64Array
var _until_update := 0.0
## The world stays the same when another scene is opened, so its time goes on.
var _start_time := -1.0


func _ready() -> void:
	tooltip_text = "FPS: frames per second\nSPS: simulation steps per second of real time. It's %d here if the simulation keeps up with real time, and orange if it doesn't.\nStep time: how long Superdex takes for each step" % _get_target()


func _process(delta: float) -> void:
	var statistics := debugger.get_statistics()
	visible = not statistics.is_empty()
	if not visible:
		return
	if _start_time < 0.0:
		_start_time = statistics.simulated_time
	%SimulatedTime.text = "%.3f s" % (statistics.simulated_time - _start_time)

	var now := Time.get_ticks_usec() / 1000000.0
	_times.push_back(now)
	_steps.push_back(statistics.steps)
	while _times.size() > 2 and now - _times[1] >= WINDOW:
		_times.remove_at(0)
		_steps.remove_at(0)
	_until_update -= delta
	if _until_update > 0.0:
		return
	_until_update = 0.25

	%FramesPerSecond.text = "%d FPS" % Engine.get_frames_per_second()
	%StepTime.text = "%.2f ms" % (statistics.time_per_tick * 1000.0 / substeps)
	var elapsed := now - _times[0]
	if debugger.paused:
		%StepsPerSecond.text = "paused"
	elif elapsed < 0.5 * WINDOW:
		%StepsPerSecond.text = "– SPS"
	else:
		var rate := (_steps[-1] - _steps[0]) / elapsed
		%StepsPerSecond.text = "%d SPS" % roundi(rate)
		# Frames and steps don't start at the same time, so a small difference doesn't mean anything.
		var is_slow := rate < 0.95 * _get_target()
		%StepsPerSecond.add_theme_color_override("font_color", SLOW_COLOR if is_slow else Color.WHITE)


func _get_target() -> int:
	return Engine.physics_ticks_per_second * substeps
