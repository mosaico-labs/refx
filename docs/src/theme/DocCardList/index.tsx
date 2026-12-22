import type { ReactNode } from 'react';
import {
  useCurrentSidebarSiblings,
  filterDocCardListItems,
  findFirstSidebarItemLink,
  useDocById,
} from '@docusaurus/plugin-content-docs/client';
import type { PropSidebarItem } from '@docusaurus/plugin-content-docs';
import type { Props } from '@theme/DocCardList';
import { Card } from '@site/src/components/DocCardGrid';
import styles from '@site/src/components/DocCardGrid/styles.module.css';

// Renders generated category index pages with the same cards as the Hub
function SidebarItemCard({ item }: { item: PropSidebarItem }): ReactNode {
  const doc = useDocById(item.type === 'link' ? item.docId ?? undefined : undefined);
  if (item.type === 'category') {
    const href = findFirstSidebarItemLink(item);
    return href ? <Card title={item.label} href={href}>{item.description}</Card> : null;
  }
  if (item.type === 'link') {
    return <Card title={item.label} href={item.href}>{item.description ?? doc?.description}</Card>;
  }
  return null;
}

function DocCardListForCurrentSidebarCategory({ className }: Props): ReactNode {
  const items = useCurrentSidebarSiblings();
  return <DocCardList items={items} className={className} />;
}

export default function DocCardList({ items, className }: Props): ReactNode {
  if (!items) {
    return <DocCardListForCurrentSidebarCategory className={className} />;
  }
  return (
    <div className={className}>
      <div className={styles.grid}>
        {filterDocCardListItems(items).map((item, index) => (
          <SidebarItemCard key={index} item={item} />
        ))}
      </div>
    </div>
  );
}
