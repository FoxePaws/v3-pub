class_name DoorHandAction
extends HandAction3D

# ==============================================================================
# НАСТРОЙКИ В ИНСПЕКТОРЕ
# ==============================================================================

# Ссылка на шарнир (петли двери), через мотор которого мы вращаем полотно.
@export var hinge: HingeJoint3D

# Ссылка на физическое тело самой двери. Если не указано, берется родительский узел.
@export var door_body: RigidBody3D

# Ссылка на дверную раму (косяк), относительно которой измеряется угол закрытия.
# Поддерживает как неподвижные StaticBody3D (дома), так и подвижные RigidBody3D (машины, шкафы).
@export var frame_body: Node3D

# Чувствительность перевода движения мыши в скорость вращения мотора.
@export_range(0.0, 20.0, 0.1) var mouse_to_speed: float = 0.04

# Максимальное усилие мотора (не дает игроку выломать дверь или протащить сквозь стены).
@export_range(0.0, 10000.0, 0.1) var motor_max_impulse: float = 20.0

# Максимальная угловая скорость открытия/закрытия двери.
@export_range(0.0, 20.0, 0.1) var max_motor_speed: float = 4.0

# Включает ли автоматическое защёлкивание двери в закрытом положении.
@export var enable_close_lock: bool = true

# Закрывать ли дверь на защёлку при старте сцены (чтобы она не болталась до первого касания).
@export var lock_on_start: bool = true

# Если true — дверь защёлкнется только если её довели до конца рукой, а не бросили на полпути.
@export var close_lock_only_while_held: bool = false

# Допуск угла в градусах, в пределах которого дверь считается закрытой.
# Сеттер автоматически пересчитывает косинус при изменении ползунка даже во время игры.
@export_range(0.0, 15.0, 0.1) var closed_angle_tolerance_degrees: float = 4.0:
	set(value):
		closed_angle_tolerance_degrees = value
		_cos_tolerance = cos(deg_to_rad(value))

# Максимальная относительная скорость вращения, ниже которой дверь считается остановившейся.
@export_range(0.0, 2.0, 0.01) var closed_angular_speed_threshold: float = 0.08:
	set(value):
		closed_angular_speed_threshold = value
		_angular_speed_threshold_sq = value * value

# ==============================================================================
# НАСТРОЙКИ ЗВУКА ЗАЩЁЛКИ
# ==============================================================================

# Аудиоплеер в 3D-пространстве для проигрывания звуков замка/защёлки.
# Если не назначен, дверь продолжит работать бесшумно без ошибок.
@export var latch_audio_player: AudioStreamPlayer3D

# Ресурс звукового профиля (деревянная, металлическая, автомобильная дверь и т.д.).
# Позволяет менять набор звуков и громкость в один клик через пресеты .tres.
@export var sound_profile: DoorSoundProfile

# Порог угловой скорости, выше которого при закрытии вместо тихого щелчка защёлки
# проиграется громкий звук захлопывания (slam_sound), если он задан в профиле.
@export_range(0.5, 10.0, 0.1) var slam_speed_threshold: float = 2.0

# ==============================================================================
# ВНУТРЕННИЕ ПЕРЕМЕННЫЕ (КЭШИРОВАНИЕ ДЛЯ ОПТИМИЗАЦИИ)
# ==============================================================================

# Эталонное направление (ось Z) закрытой двери в локальном пространстве рамы.
# Используется для подвижных рам (RigidBody3D), которые вращаются вместе с машиной/шкафом.
var _closed_local_forward: Vector3 = Vector3.FORWARD

# Флаг того, что рама является неподвижной (StaticBody3D).
var _is_static_frame: bool = false

# Заранее вычисленный мировой вектор закрытой двери для неподвижных рам (StaticBody3D).
var _cached_static_world_forward: Vector3 = Vector3.FORWARD

# Исходные настройки лимитов шарнира (сохраняются на старте для восстановления при открытии).
var _orig_use_limit: bool = false
var _orig_limit_lower: float = 0.0
var _orig_limit_upper: float = 0.0

# Предварительно вычисленные константы для быстрых проверок в физическом цикле.
var _cos_tolerance: float = 1.0
var _angular_speed_threshold_sq: float = 0.0
var _slam_speed_threshold_sq: float = 4.0

# Флаг готовности расчетов, флаг защёлкнутого состояния и флаг того, что дверь открывали.
var _is_initialized: bool = false
var _is_locked: bool = false
var _has_left_closed_position: bool = false

# Максимальная скорость двери при входе в зону закрытия (чтобы отличить тихое закрытие от удара).
var _peak_closing_speed_sq: float = 0.0

# Знак инверсии мыши в зависимости от того, с какой стороны двери игрок взялся за ручку.
var _active_mouse_sign: float = 1.0

# ==============================================================================
# ИНИЦИАЛИЗАЦИЯ
# ==============================================================================

func _ready() -> void:
	# По умолчанию отключаем физический тик, пока не убедимся, что все узлы на месте.
	set_physics_process(false)

	if hinge == null:
		push_warning("DoorHandAction: не назначен HingeJoint3D")
		return

	if door_body == null:
		door_body = get_parent() as RigidBody3D
		if door_body == null:
			push_warning("DoorHandAction: не найден RigidBody3D двери")
			return

	if frame_body == null:
		push_warning("DoorHandAction: не назначена рама двери")
		return

	# Определяем тип рамы: неподвижная (StaticBody3D) или динамическая (RigidBody3D).
	_is_static_frame = frame_body is StaticBody3D

	# 1. Вычисляем эталонные векторы закрытой двери.
	# ВАЖНО: используем .orthonormalized(), чтобы очистить матрицу от масштаба (Scale),
	# иначе растянутая или отзеркаленная рама исказит длину вектора.
	var frame_basis: Basis = frame_body.global_transform.basis.orthonormalized()
	var door_forward_world: Vector3 = door_body.global_transform.basis.z.normalized()

	_closed_local_forward = (frame_basis.inverse() * door_forward_world).normalized()
	_cached_static_world_forward = door_forward_world

	# 2. Сохраняем исходные лимиты угла открытия шарнира (нужны для защёлкивания на машинах).
	_orig_use_limit = hinge.get_flag(HingeJoint3D.FLAG_USE_LIMIT)
	_orig_limit_lower = hinge.get_param(HingeJoint3D.PARAM_LIMIT_LOWER)
	_orig_limit_upper = hinge.get_param(HingeJoint3D.PARAM_LIMIT_UPPER)

	# 3. Заранее считаем косинус допуска и квадраты скоростей.
	_cos_tolerance = cos(deg_to_rad(closed_angle_tolerance_degrees))
	_angular_speed_threshold_sq = closed_angular_speed_threshold * closed_angular_speed_threshold
	_slam_speed_threshold_sq = slam_speed_threshold * slam_speed_threshold

	# Выключаем мотор на старте.
	hinge.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, false)

	# Подписываемся на сигнал сна двери: когда дверь засыпает, скрипт отключает _physics_process.
	door_body.sleeping_state_changed.connect(_on_door_sleeping_changed)

	_is_initialized = true

	# 4. Если включено закрытие на защёлку при старте — фиксируем полотно без звука (false).
	if enable_close_lock and lock_on_start:
		_lock_door(false)
	else:
		_update_physics_process_state()
# ==============================================================================
# УПРАВЛЕНИЕ АКТИВНОСТЬЮ ФИЗИЧЕСКОГО ТИКА И БЛОКИРОВКОЙ
# ==============================================================================

func _on_door_sleeping_changed() -> void:
	_update_physics_process_state()

func _update_physics_process_state() -> void:
	# Физический цикл нужен ТОЛЬКО если включена авто-защёлка, дверь не защёлкнута 
	# и либо игрок держит её в руке, либо она ещё движется (не уснула).
	var should_process: bool = (
		_is_initialized
		and enable_close_lock
		and not _is_locked
		and (is_active or not door_body.sleeping)
	)
	set_physics_process(should_process)

# Фиксирует дверь на защёлку и проигрывает соответствующий звук из профиля.
func _lock_door(play_sound: bool = true) -> void:
	_is_locked = true

	if _is_static_frame:
		# Для дома/стены (StaticBody3D): полностью замораживаем физику (0% нагрузки на CPU).
		door_body.linear_velocity = Vector3.ZERO
		door_body.angular_velocity = Vector3.ZERO
		door_body.freeze = true
	else:
		# Для машины/шкафа (RigidBody3D): НЕ используем freeze = true, иначе дверь зависнет 
		# в мировых координатах при движении машины! Зажимаем лимиты шарнира в 0.
		if frame_body is RigidBody3D:
			door_body.angular_velocity = (frame_body as RigidBody3D).angular_velocity
		hinge.set_flag(HingeJoint3D.FLAG_USE_LIMIT, true)
		hinge.set_param(HingeJoint3D.PARAM_LIMIT_LOWER, 0.0)
		hinge.set_param(HingeJoint3D.PARAM_LIMIT_UPPER, 0.0)

	# Проигрываем звук закрытия (если это не стартовая загрузка сцены)
	if play_sound and latch_audio_player != null and sound_profile != null:
		# Если дверь захлопнулась с высокой скоростью и в профиле есть slam_sound — играем его
		if _peak_closing_speed_sq >= _slam_speed_threshold_sq and sound_profile.slam_sound != null:
			_play_profile_sound(sound_profile.slam_sound)
		elif sound_profile.latch_sound != null:
			_play_profile_sound(sound_profile.latch_sound)

	_peak_closing_speed_sq = 0.0
	set_physics_process(false)

# Снимает дверь с защёлки при захвате ручки игроком и проигрывает звук открытия.
func _unlock_door() -> void:
	var was_locked: bool = _is_locked

	_is_locked = false
	door_body.freeze = false
	door_body.sleeping = false

	# Для подвижных рам восстанавливаем исходные рабочие углы открытия шарнира.
	if not _is_static_frame:
		hinge.set_flag(HingeJoint3D.FLAG_USE_LIMIT, _orig_use_limit)
		hinge.set_param(HingeJoint3D.PARAM_LIMIT_LOWER, _orig_limit_lower)
		hinge.set_param(HingeJoint3D.PARAM_LIMIT_UPPER, _orig_limit_upper)

	# Если дверь была защёлкнута и в профиле задан звук открытия ручки — проигрываем его
	if was_locked and latch_audio_player != null and sound_profile != null:
		if sound_profile.unlatch_sound != null:
			_play_profile_sound(sound_profile.unlatch_sound)

# Вспомогательный метод для запуска звука с параметрами громкости и тона из DoorSoundProfile.
func _play_profile_sound(stream: AudioStream) -> void:
	latch_audio_player.stream = stream
	latch_audio_player.volume_db = sound_profile.volume_db
	var spread: float = sound_profile.pitch_randomness
	latch_audio_player.pitch_scale = randf_range(1.0 - spread, 1.0 + spread)
	latch_audio_player.play()

# ==============================================================================
# ВЗАИМОДЕЙСТВИЕ С РУЧКОЙ ДВЕРИ
# ==============================================================================

func begin(target_hand: HandController, target_handle: InteractionHandle3D) -> bool:
	if not _is_initialized:
		return false

	# Снимаем дверь с защёлки перед началом взаимодействия.
	_unlock_door()

	if not super.begin(target_hand, target_handle):
		_update_physics_process_state()
		return false

	_has_left_closed_position = false
	_peak_closing_speed_sq = 0.0
	_active_mouse_sign = target_handle.mouse_y_sign

	# Настраиваем и включаем мотор шарнира.
	hinge.set_param(HingeJoint3D.PARAM_MOTOR_MAX_IMPULSE, motor_max_impulse)
	hinge.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, true)

	# Включаем _physics_process для отслеживания выхода двери из закрытого положения.
	_update_physics_process_state()
	return true

func on_mouse_motion(relative: Vector2) -> void:
	if not is_active or hinge == null:
		return

	# Переводим движение мыши в целевую скорость мотора с ограничением максимума.
	var target_velocity: float = clampf(
		-relative.y * mouse_to_speed * _active_mouse_sign,
		-max_motor_speed,
		max_motor_speed
	)
	hinge.set_param(HingeJoint3D.PARAM_MOTOR_TARGET_VELOCITY, target_velocity)

func end() -> void:
	if hinge != null:
		hinge.set_flag(HingeJoint3D.FLAG_ENABLE_MOTOR, false)

	if door_body != null:
		# Оставляем дверь разбуженной, чтобы она по инерции долетела до проема и защёлкнулась.
		door_body.sleeping = false

	super.end()
	_update_physics_process_state()

# ==============================================================================
# ФИЗИЧЕСКИЙ ЦИКЛ (ПРОВЕРКА АВТО-ЗАЩЁЛКИВАНИЯ)
# ==============================================================================

func _physics_process(_delta: float) -> void:
	var near_closed: bool = _is_near_closed_position()
	var current_speed_sq: float = _get_relative_angular_speed_sq()

	# Запоминаем пиковую скорость при подлёте к закрытой зоне, чтобы понять,
	# тихо закрыли дверь или сильно хлопнули ею.
	if near_closed and current_speed_sq > _peak_closing_speed_sq:
		_peak_closing_speed_sq = current_speed_sq
	elif not near_closed:
		_peak_closing_speed_sq = current_speed_sq

	if is_active:
		# Фиксируем факт, что дверь вывели из закрытого положения.
		if not near_closed:
			_has_left_closed_position = true
			return

		# Если включен режим защёлкивания ТОЛЬКО при доведении рукой:
		# проверяем, что дверь уже открывали, вернули в проём и остановили движение.
		if close_lock_only_while_held and _has_left_closed_position:
			if current_speed_sq <= _angular_speed_threshold_sq:
				end() # Автоматически отпускаем захват руки, так как дверь захлопнулась
				_lock_door(true)
		return

	# --- Ниже код выполняется только когда игрок НЕ держит ручку ---

	# Если включено защёлкивание только при удержании рукой — брошенную дверь не защёлкиваем.
	if close_lock_only_while_held:
		return

	# Если дверь даже не открывали (просто дёрнули за ручку) — не защёлкиваем.
	if not _has_left_closed_position:
		return

	# Проверяем, вернулась ли дверь в зону закрытия.
	if not near_closed:
		return

	# Проверяем квадрат относительной угловой скорости (работает даже в едущей машине).
	if current_speed_sq > _angular_speed_threshold_sq:
		return

	# Защёлкиваем дверь со звуком.
	_lock_door(true)

# ==============================================================================
# ВСПОМОГАТЕЛЬНЫЕ МАТЕМАТИЧЕСКИЕ МЕТОДЫ
# ==============================================================================

# Возвращает квадрат угловой скорости двери ОТНОСИТЕЛЬНО рамы.
# Если машина сама входит в поворот, вращение кузова вычитается из вращения двери.
func _get_relative_angular_speed_sq() -> float:
	var rel_ang_vel: Vector3 = door_body.angular_velocity
	if not _is_static_frame and frame_body is RigidBody3D:
		rel_ang_vel -= (frame_body as RigidBody3D).angular_velocity
	return rel_ang_vel.length_squared()

# Быстрая проверка угла закрытия (гибрид для StaticBody3D и RigidBody3D рам).
func _is_near_closed_position() -> bool:
	var expected_world_forward: Vector3
	
	if _is_static_frame:
		# Быстрый путь для StaticBody3D рамы: берем готовый вектор без матричных расчетов.
		expected_world_forward = _cached_static_world_forward
	else:
		# Универсальный путь для подвижной RigidBody3D рамы: 
		# очищаем её текущий базис от масштаба и переводим эталонный вектор в мировые координаты.
		var frame_basis: Basis = frame_body.global_transform.basis.orthonormalized()
		expected_world_forward = (frame_basis * _closed_local_forward).normalized()

	var current_world_forward: Vector3 = door_body.global_transform.basis.z.normalized()

	# Скалярное произведение (dot) двух единичных векторов равно косинусу угла между ними.
	return expected_world_forward.dot(current_world_forward) >= _cos_tolerance
