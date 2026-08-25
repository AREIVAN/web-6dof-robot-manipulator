export function fixed(value: number, digits = 3) {
  return Number.isFinite(value) ? value.toFixed(digits) : '—';
}

export function signed(value: number, digits = 2) {
  if (!Number.isFinite(value)) return '—';
  return `${value >= 0 ? '+' : ''}${value.toFixed(digits)}`;
}

export function matrixRows(elements: readonly number[]) {
  return Array.from({ length: 4 }, (_, row) => elements.slice(row * 4, row * 4 + 4));
}
