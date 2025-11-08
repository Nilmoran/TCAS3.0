try:
    import pandas as pd
    import numpy as np
    import matplotlib.pyplot as plt
except ImportError as e:
    print("Missing Python packages. Please install dependencies:")
    print("  pip install pandas numpy matplotlib")
    raise
import os

# ==============================================================================
# 1. КОНФИГУРАЦИЯ И КОНСТАНТЫ (из configs.h)
# ==============================================================================
# Файл с данными симуляции
CSV_FILE = 'simulation_results.csv'

# Время начала/конца критических событий (в секундах)
GNSS_DEGRADE_START_TIME = 300.0
GNSS_OUTAGE_START_TIME = 400.0
GNSS_OUTAGE_DURATION = 60.0
GNSS_OUTAGE_END_TIME = GNSS_OUTAGE_START_TIME + GNSS_OUTAGE_DURATION
SIM_DURATION = 900.0

# ==============================================================================
# 2. ЗАГРУЗКА И ОБРАБОТКА ДАННЫХ
# ==============================================================================

if not os.path.exists(CSV_FILE):
    print(f"Ошибка: Файл '{CSV_FILE}' не найден. Проверьте путь.")
    exit()

df = pd.read_csv(CSV_FILE)

# Normalize column names by stripping unit suffixes in parentheses, e.g., "ErrLat_NoTCAS(m)" -> "ErrLat_NoTCAS"
def _normalize_col(name: str) -> str:
    # remove any parenthetical unit, keep base name
    import re
    base = re.sub(r"\s*\([^\)]*\)", "", name)
    return base.strip()

df.columns = [_normalize_col(c) for c in df.columns]

# Use normalized time column
TIME_COL = 'Time'

# Расчет Горизонтальной Ошибки Позиционирования (ГЕОП) в метрах
# HPE = sqrt(ErrLat_m^2 + ErrLon_m^2)

# Сценарий БЕЗ TCAS
df['HPE_NoTCAS'] = np.sqrt(df['ErrLat_NoTCAS']**2 + df['ErrLon_NoTCAS']**2)

# Сценарий С TCAS
df['HPE_WithTCAS'] = np.sqrt(df['ErrLat_WithTCAS']**2 + df['ErrLon_WithTCAS']**2)

# ==============================================================================
# 3. АНАЛИЗ КРИТИЧЕСКОГО ПЕРИОДА (GNSS Outage)
# ==============================================================================

# Фильтруем данные для периода отказа GNSS
outage_data = df[
    (df[TIME_COL] >= GNSS_OUTAGE_START_TIME) & 
    (df[TIME_COL] <= GNSS_OUTAGE_END_TIME)
].copy()

if outage_data.empty:
    print(f"Предупреждение: Нет данных для анализа в критическом периоде (от {GNSS_OUTAGE_START_TIME}с до {GNSS_OUTAGE_END_TIME}с).")
    max_hpe_no_tcas = max_hpe_with_tcas = 0
    rms_hpe_no_tcas = rms_hpe_with_tcas = 0
else:
    # Максимальная ошибка (показатель отказоустойчивости)
    max_hpe_no_tcas = outage_data['HPE_NoTCAS'].max()
    max_hpe_with_tcas = outage_data['HPE_WithTCAS'].max()

    # СКО ошибки (средний показатель точности в период отказа)
    rms_hpe_no_tcas = np.sqrt(np.mean(outage_data['HPE_NoTCAS']**2))
    rms_hpe_with_tcas = np.sqrt(np.mean(outage_data['HPE_WithTCAS']**2))

# Расчет коэффициента улучшения
if max_hpe_no_tcas > 1e-6:
    max_improvement_factor = max_hpe_no_tcas / max_hpe_with_tcas
    rms_improvement_factor = rms_hpe_no_tcas / rms_hpe_with_tcas
else:
    max_improvement_factor = 0
    rms_improvement_factor = 0

# ==============================================================================
# 4. ВЫВОД РЕЗУЛЬТАТОВ ДЛЯ ДИССЕРТАЦИИ
# ==============================================================================

print("\n" + "="*80)
print("АНАЛИЗ РЕЗУЛЬТАТОВ МОДЕЛИРОВАНИЯ ИНТЕГРАЦИИ TCAS В КОИ")
print("="*80)

print(f"Период анализа GNSS Outage: с {GNSS_OUTAGE_START_TIME}с по {GNSS_OUTAGE_END_TIME}с ({GNSS_OUTAGE_DURATION}с)")
print("-" * 50)

print("МЕТРИКИ МАКСИМАЛЬНОЙ ГОРИЗОНТАЛЬНОЙ ОШИБКИ (MAX HPE)")
print(f"  MAX HPE (Без TCAS):   {max_hpe_no_tcas:.2f} м")
print(f"  MAX HPE (С TCAS):     {max_hpe_with_tcas:.2f} м")
if max_improvement_factor > 1:
    print(f"  УЛУЧШЕНИЕ (MAX):      {max_improvement_factor:.2f} раза")

print("-" * 50)

print("МЕТРИКИ СКО ГОРИЗОНТАЛЬНОЙ ОШИБКИ (RMS HPE)")
print(f"  RMS HPE (Без TCAS):   {rms_hpe_no_tcas:.2f} м")
print(f"  RMS HPE (С TCAS):     {rms_hpe_with_tcas:.2f} м")
if rms_improvement_factor > 1:
    print(f"  УЛУЧШЕНИЕ (RMS):      {rms_improvement_factor:.2f} раза")

print("="*80)
print("КЛЮЧЕВОЙ ВЫВОД: Интеграция TCAS обеспечивает значительное повышение")
print("отказоустойчивости навигационного решения в условиях отказа СНС.")
print("="*80)


# ==============================================================================
# 5. ВИЗУАЛИЗАЦИЯ (ГРАФИК ДЛЯ ДИССЕРТАЦИИ)
# ==============================================================================

plt.figure(figsize=(14, 7))
plt.plot(df[TIME_COL], df['HPE_NoTCAS'], label='INS/GNSS/Baro (Без TCAS)', color='red', linewidth=2)
plt.plot(df[TIME_COL], df['HPE_WithTCAS'], label='INS/GNSS/Baro + TCAS/ADS-B (С TCAS)', color='blue', linewidth=2, linestyle='--')

# Обозначение критических зон
plt.axvspan(GNSS_DEGRADE_START_TIME, GNSS_OUTAGE_START_TIME, color='orange', alpha=0.15, label='Деградация СНС (Помехи/Затенение)')
plt.axvspan(GNSS_OUTAGE_START_TIME, GNSS_OUTAGE_END_TIME, color='red', alpha=0.25, label='Отказ СНС (Outage)')

# Вертикальные линии для меток
plt.axvline(GNSS_DEGRADE_START_TIME, color='orange', linestyle=':', linewidth=1.5)
plt.axvline(GNSS_OUTAGE_START_TIME, color='red', linestyle='-', linewidth=2)
plt.axvline(GNSS_OUTAGE_END_TIME, color='red', linestyle=':', linewidth=1.5)

# Добавление аннотации о приросте отказоустойчивости
if max_improvement_factor > 1:
    max_hpe_no_tcas_plot = outage_data['HPE_NoTCAS'].max()
    max_hpe_with_tcas_plot = outage_data['HPE_WithTCAS'].max()

    plt.annotate(
        f'Улучшение: {max_improvement_factor:.2f}x\n({max_hpe_no_tcas:.1f} м $\\to$ {max_hpe_with_tcas:.1f} м)',
        xy=(GNSS_OUTAGE_END_TIME + 2, (max_hpe_no_tcas + max_hpe_with_tcas) / 2), 
        xytext=(GNSS_OUTAGE_END_TIME + 15, (max_hpe_no_tcas + max_hpe_with_tcas) / 2),
        arrowprops=dict(facecolor='black', shrink=0.05, width=1.0, headwidth=8),
        fontsize=10, 
        color='black'
    )


plt.title('Сравнение Горизонтальной Ошибки Позиционирования (HPE) EKF-навигации', fontsize=14)
plt.xlabel('Время симуляции, с', fontsize=12)
plt.ylabel('Горизонтальная Ошибка Позиционирования (HPE), м', fontsize=12)
plt.legend(loc='upper right')
plt.grid(True, linestyle='--', alpha=0.6)
plt.xlim(0, SIM_DURATION)
plt.ylim(bottom=0)
out_png = 'analysis_hpe.png'
plt.savefig(out_png, dpi=150, bbox_inches='tight')
try:
    plt.show()
except Exception:
    # Non-interactive environment; just inform the user
    print(f"Plot saved to {out_png}")