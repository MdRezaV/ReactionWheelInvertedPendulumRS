import { AlertCircle, X } from 'lucide-react'
import type { ToastItem } from '../hooks/useSimulation'

interface ToastLogProps {
  toasts: ToastItem[]
  onDismiss: (id: string) => void
}

export default function ToastLog({ toasts, onDismiss }: ToastLogProps) {
  if (toasts.length === 0) return null

  return (
    <div className="fixed bottom-4 right-4 z-50 flex flex-col gap-2 max-w-sm">
      {toasts.map((t) => (
        <div
          key={t.id}
          className="flex items-start gap-2.5 px-3.5 py-2.5 rounded-[10px] border border-negative/40 bg-white text-ink text-[13px]"
        >
          <AlertCircle size={16} strokeWidth={1.5} className="text-negative flex-shrink-0 mt-0.5" />
          <span className="flex-1 leading-relaxed text-secondary">{t.message}</span>
          <button
            onClick={() => onDismiss(t.id)}
            className="text-muted hover:text-ink transition-colors duration-150 cursor-pointer"
          >
            <X size={16} strokeWidth={1.5} />
          </button>
        </div>
      ))}
    </div>
  )
}
