import * as Dialog from "@radix-ui/react-dialog";
import * as Select from "@radix-ui/react-select";
import * as Slider from "@radix-ui/react-slider";
import * as Switch from "@radix-ui/react-switch";
import * as Tabs from "@radix-ui/react-tabs";
import * as Tooltip from "@radix-ui/react-tooltip";
import { CaretDown, Check, X } from "@phosphor-icons/react";
import { useId } from "react";
import type { ButtonHTMLAttributes, InputHTMLAttributes, ReactNode } from "react";

export const cx = (...classes: Array<string | false | null | undefined>) =>
  classes.filter(Boolean).join(" ");

interface ButtonProps extends ButtonHTMLAttributes<HTMLButtonElement> {
  intent?: "primary" | "quiet" | "danger" | "ghost";
  icon?: ReactNode;
}

export function Button({
  intent = "quiet",
  icon,
  children,
  className,
  ...props
}: ButtonProps) {
  return (
    <button className={cx("button", `button--${intent}`, className)} {...props}>
      {icon}
      {children && <span>{children}</span>}
    </button>
  );
}

export function IconButton({
  label,
  children,
  className,
  ...props
}: ButtonHTMLAttributes<HTMLButtonElement> & { label: string; children: ReactNode }) {
  return (
    <Tooltip.Provider delayDuration={350}>
      <Tooltip.Root>
        <Tooltip.Trigger asChild>
          <button className={cx("icon-button", className)} aria-label={label} {...props}>
            {children}
          </button>
        </Tooltip.Trigger>
        <Tooltip.Portal>
          <Tooltip.Content className="tooltip" sideOffset={8}>
            {label}
            <Tooltip.Arrow className="tooltip-arrow" />
          </Tooltip.Content>
        </Tooltip.Portal>
      </Tooltip.Root>
    </Tooltip.Provider>
  );
}

export function Field({
  label,
  suffix,
  className,
  ...props
}: InputHTMLAttributes<HTMLInputElement> & { label: string; suffix?: string }) {
  return (
    <label className={cx("field", className)}>
      <span className="field__label">{label}</span>
      <span className="field__control">
        <input {...props} />
        {suffix && <span className="field__suffix">{suffix}</span>}
      </span>
    </label>
  );
}

export function SelectField({
  label,
  help,
  value,
  placeholder,
  options,
  disabled,
  onValueChange,
}: {
  label: string;
  help?: string;
  value: string;
  placeholder: string;
  options: Array<{ value: string; label: string }>;
  disabled?: boolean;
  onValueChange: (value: string) => void;
}) {
  const labelId = useId();
  return (
    <div className="field">
      <span className="field__label" id={labelId}>{label}</span>
      <Select.Root value={value} disabled={disabled} onValueChange={onValueChange}>
        <Select.Trigger className="field__control select-trigger" aria-labelledby={labelId}>
          <Select.Value placeholder={placeholder} />
          <Select.Icon asChild><CaretDown className="select-trigger__icon" size={14} weight="bold" /></Select.Icon>
        </Select.Trigger>
        <Select.Portal>
          <Select.Content className="select-content" position="popper" sideOffset={6} collisionPadding={12}>
            <Select.Viewport className="select-viewport">
              {options.map((option) => (
                <Select.Item className="select-item" value={option.value} key={option.value}>
                  <Select.ItemText>{option.label}</Select.ItemText>
                  <Select.ItemIndicator className="select-item__indicator"><Check size={14} weight="bold" /></Select.ItemIndicator>
                </Select.Item>
              ))}
            </Select.Viewport>
          </Select.Content>
        </Select.Portal>
      </Select.Root>
      {help && <small className="field__help">{help}</small>}
    </div>
  );
}

export function Range({
  label,
  value,
  min,
  max,
  step,
  suffix,
  onValueChange,
}: {
  label: string;
  value: number;
  min: number;
  max: number;
  step: number;
  suffix: string;
  onValueChange: (value: number) => void;
}) {
  return (
    <label className="range-field">
      <span className="range-field__header">
        <span>{label}</span>
        <strong>
          {value.toFixed(step < 0.1 ? 2 : 1)} {suffix}
        </strong>
      </span>
      <Slider.Root
        className="slider"
        value={[value]}
        min={min}
        max={max}
        step={step}
        onValueChange={([next]) => onValueChange(next)}
      >
        <Slider.Track className="slider__track">
          <Slider.Range className="slider__range" />
        </Slider.Track>
        <Slider.Thumb className="slider__thumb" />
      </Slider.Root>
    </label>
  );
}

export function Toggle({
  checked,
  onCheckedChange,
  label,
}: {
  checked: boolean;
  onCheckedChange: (checked: boolean) => void;
  label: string;
}) {
  return (
    <label className="toggle-row">
      <span>{label}</span>
      <Switch.Root className="switch" checked={checked} onCheckedChange={onCheckedChange}>
        <Switch.Thumb className="switch__thumb" />
      </Switch.Root>
    </label>
  );
}

export const Segmented = ({
  value,
  options,
  onChange,
}: {
  value: string;
  options: Array<{ value: string; label: string }>;
  onChange: (value: string) => void;
}) => (
  <Tabs.Root className="segmented" value={value} onValueChange={onChange}>
    <Tabs.List aria-label="显示模式">
      {options.map((option) => (
        <Tabs.Trigger key={option.value} value={option.value}>
          {option.label}
        </Tabs.Trigger>
      ))}
    </Tabs.List>
  </Tabs.Root>
);

export function Modal({
  open,
  onOpenChange,
  title,
  description,
  children,
  footer,
  dismissible = true,
}: {
  open: boolean;
  onOpenChange: (open: boolean) => void;
  title: string;
  description?: string;
  children: ReactNode;
  footer?: ReactNode;
  dismissible?: boolean;
}) {
  return (
    <Dialog.Root
      open={open}
      onOpenChange={(nextOpen) => {
        if (nextOpen || dismissible) onOpenChange(nextOpen);
      }}
    >
      <Dialog.Portal>
        <Dialog.Overlay className="modal-overlay" />
        <Dialog.Content
          className="modal-content"
          onEscapeKeyDown={(event) => {
            if (!dismissible) event.preventDefault();
          }}
          onPointerDownOutside={(event) => {
            if (!dismissible) event.preventDefault();
          }}
        >
          <div className="modal-head">
            <div>
              <Dialog.Title>{title}</Dialog.Title>
              {description && <Dialog.Description>{description}</Dialog.Description>}
            </div>
            <Dialog.Close asChild>
              <IconButton label="关闭" disabled={!dismissible}>
                <X size={18} weight="bold" />
              </IconButton>
            </Dialog.Close>
          </div>
          <div className="modal-body">{children}</div>
          {footer && <div className="modal-footer">{footer}</div>}
        </Dialog.Content>
      </Dialog.Portal>
    </Dialog.Root>
  );
}

export const StatusDot = ({ state }: { state: "online" | "warning" | "offline" }) => (
  <span className={cx("status-dot", `status-dot--${state}`)} aria-hidden="true" />
);
