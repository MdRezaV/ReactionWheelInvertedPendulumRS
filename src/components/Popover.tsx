import { useEffect, useRef, useState, type ReactNode } from 'react'

export default function Popover({ label, button, children, className = '', align = 'right', above = false }: {
  label: string
  button: ReactNode
  children: (close: () => void) => ReactNode
  className?: string
  align?: 'right' | 'left'
  above?: boolean
}) {
  const [open, setOpen] = useState(false)
  const ref = useRef<HTMLDivElement>(null)
  useEffect(() => {
    if (!open) return
    const down = (e: Event) => {
      if (!ref.current?.contains(e.target as Node)) setOpen(false)
    }
    const key = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        setOpen(false)
        ref.current?.querySelector('button')?.focus()
      }
    }
    document.addEventListener('pointerdown', down)
    document.addEventListener('focusin', down)
    document.addEventListener('keydown', key)
    return () => {
      document.removeEventListener('pointerdown', down)
      document.removeEventListener('focusin', down)
      document.removeEventListener('keydown', key)
    }
  }, [open])
  return <div ref={ref} className="popover">
    <button className={className} aria-label={label} title={label} aria-expanded={open}
      onClick={() => setOpen(v => !v)}>{button}</button>
    {open && <div className={'menu ' + align + (above ? ' above' : '')}>
      {children(() => setOpen(false))}
    </div>}
  </div>
}
