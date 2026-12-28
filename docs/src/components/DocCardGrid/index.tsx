import type { ReactNode } from 'react';
import Link from '@docusaurus/Link';
import {
  BookOpenTextIcon,
  RocketIcon,
  LightbulbIcon,
  CompassIcon,
  CubeIcon,
  GlobeHemisphereWestIcon,
  ArrowsClockwiseIcon,
  FunctionIcon,
  VectorThreeIcon,
  TagIcon,
  GaugeIcon,
  CrosshairIcon,
  CaretRightIcon,
  MapPinIcon,
  ArrowsLeftRightIcon,
  PuzzlePieceIcon,
  WarningIcon,
  StackIcon,
  AirplaneTiltIcon,
  CodeIcon,
} from '@phosphor-icons/react';
import styles from './styles.module.css';

const ICON_PROPS = { size: 20, weight: 'fill' } as const;

const ICONS: Record<string, ReactNode> = {
  book: <BookOpenTextIcon {...ICON_PROPS} />,
  rocket: <RocketIcon {...ICON_PROPS} />,
  bulb: <LightbulbIcon {...ICON_PROPS} />,
  compass: <CompassIcon {...ICON_PROPS} />,
  cube: <CubeIcon {...ICON_PROPS} />,
  globe: <GlobeHemisphereWestIcon {...ICON_PROPS} />,
  transform: <ArrowsClockwiseIcon {...ICON_PROPS} />,
  function: <FunctionIcon {...ICON_PROPS} />,
  axes: <VectorThreeIcon {...ICON_PROPS} />,
  tag: <TagIcon {...ICON_PROPS} />,
  gauge: <GaugeIcon {...ICON_PROPS} />,
  crosshair: <CrosshairIcon {...ICON_PROPS} />,
  pin: <MapPinIcon {...ICON_PROPS} />,
  swap: <ArrowsLeftRightIcon {...ICON_PROPS} />,
  puzzle: <PuzzlePieceIcon {...ICON_PROPS} />,
  warning: <WarningIcon {...ICON_PROPS} />,
  stack: <StackIcon {...ICON_PROPS} />,
  attitude: <AirplaneTiltIcon {...ICON_PROPS} />,
  code: <CodeIcon {...ICON_PROPS} />,
};

type CardProps = {
  title: string;
  href: string;
  icon?: string;
  full?: boolean;
  children?: ReactNode;
};

type SectionProps = {
  title: string;
  description?: string;
  children: ReactNode;
};

export function Card({ title, href, icon, full, children }: CardProps): ReactNode {
  return (
    <Link to={href} className={`${styles.card}${full ? ` ${styles.cardFull}` : ''}`}>
      {icon && ICONS[icon] && <span className={styles.icon}>{ICONS[icon]}</span>}
      <span className={styles.cardText}>
        <span className={styles.cardTitle}>{title}</span>
        {children && <span className={styles.cardDescription}>{children}</span>}
      </span>
      <span className={styles.chevron}><CaretRightIcon size={14} weight="bold" /></span>
    </Link>
  );
}

export function Section({ title, description, children }: SectionProps): ReactNode {
  return (
    <div className={styles.section}>
      <div className={styles.sectionTitle}>{title}</div>
      {description && <p className={styles.sectionDescription}>{description}</p>}
      <div className={styles.grid}>{children}</div>
    </div>
  );
}

export default function DocCardGrid({ children }: { children: ReactNode }): ReactNode {
  return <div>{children}</div>;
}
