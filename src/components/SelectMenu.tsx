import { ChevronDown, type LucideIcon } from 'lucide-react'

export interface SelectOption<T extends string> {
  value: T
  label: string
}

export default function SelectMenu<T extends string>({ value, options, onChange, ariaLabel, icon: Icon }: {
  value: T
  options: Array<SelectOption<T>>
  onChange: (value: T) => void
  ariaLabel?: string
  icon?: LucideIcon
}) {
  return <div className={'select-menu' + (Icon ? ' has-icon' : '')}>
    {Icon && <Icon size={16}/>}
    <select value={value} aria-label={ariaLabel || options.find(o => o.value === value)?.label}
      onChange={e => onChange(e.currentTarget.value as T)}>
      {options.map(o => <option value={o.value} key={o.value}>{o.label}</option>)}
    </select>
    <ChevronDown size={15}/>
  </div>
}
