class_name DoorSoundProfile
extends Resource

# Звук срабатывания защёлки при закрытии двери
@export var latch_sound: AudioStream

# Звук нажатия ручки / снятия с защёлки при открытии
@export var unlatch_sound: AudioStream

# (Опционально) Звук сильного захлопывания двери, если её бросили с большой скоростью
@export var slam_sound: AudioStream

# Диапазон громкости в децибелах для этого типа двери (например, для шкафа тише, для машины громче)
@export_range(-40.0, 6.0, 0.5) var volume_db: float = 0.0

# Насколько сильно меняется высота тона при каждом срабатывании (0.05 = ±5%)
@export_range(0.0, 0.3, 0.01) var pitch_randomness: float = 0.05
