import csv from '../../measurements/printed-parts.csv?raw'
import json from '../../measurements/printed-parts.json?raw'
import { triggerDownload } from './presets'

// Ship the generated reports verbatim so exports and project files agree.
export function exportGeometry(format: 'csv' | 'json') {
  const blob = format === 'csv'
    ? new Blob([csv], { type: 'text/csv;charset=utf-8' })
    : new Blob([json], { type: 'application/json' })
  triggerDownload(blob, 'printed-parts.' + format)
}
