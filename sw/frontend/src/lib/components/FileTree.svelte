<script lang="ts">
  import FileTree from "./FileTree.svelte";
  import { alertStore } from "$lib/alertStore.svelte";
  import { sdCardStore } from "$lib/sdCardStore.svelte";
  import Icon from "$lib/Icon.svelte";
  import type { SdTreeNode } from "$lib/types";
  import { nodeKey } from "$lib/sdTree";
import { parseJsonResponse, parseJsonResponseAllowEmpty } from "$lib/api";
import { firmwareApi } from "$lib/firmwareApi.svelte";

  interface Props {
    node: SdTreeNode;
    isRoot?: boolean;
    allowedExtensions?: string[];
    onFileSelect?: (path: string) => void;
    parentPath?: string;
    onUploadSuccess?: () => void;
    /** Set on child nodes: the root owns the one file input. */
    requestUpload?: (folder: string) => void;
  }

  let { node, isRoot = true, allowedExtensions = [".json"], onFileSelect, parentPath = "", onUploadSuccess, requestUpload }: Props = $props();

  let isUploading = $state(false);
  let fileInputForUpload = $state<HTMLInputElement | null>(null);
  let uploadTargetFolder = $state("");

  let confirmDeletePath = $state<string | null>(null);
  let confirmDeleteIsFolder = $state<boolean>(false);

  function triggerDelete(path: string, isFolder: boolean, e: Event) {
    e.preventDefault();
    e.stopPropagation();
    confirmDeletePath = path;
    confirmDeleteIsFolder = isFolder;
  }

  function cancelDelete(e: Event) {
    e.preventDefault();
    e.stopPropagation();
    confirmDeletePath = null;
  }

  async function executeDelete(e: Event) {
    e.preventDefault();
    e.stopPropagation();
    if (!confirmDeletePath) return;

    const path = confirmDeletePath;
    const isFolder = confirmDeleteIsFolder;
    confirmDeletePath = null;

    try {
      const response = await firmwareApi.deleteSdFile(path, isFolder);
      await parseJsonResponseAllowEmpty(response);
      
      alertStore.add(`Successfully deleted ${path}`, "success");
      if (onUploadSuccess) onUploadSuccess();
    } catch (err) {
      console.error(err);
      alertStore.add("Failed to delete: " + sdCardStore.explain(err), "error");
    }
  }

  let isCreatingFolder = $state(false);
  let newFolderName = $state("");
  let newFolderInput = $state<HTMLInputElement | null>(null);

  $effect(() => {
    if (isCreatingFolder && newFolderInput) {
      newFolderInput.focus();
      newFolderInput.select();
    }
  });

  const toggleId = $props.id();
  let open = $state(true);

  function triggerAddFolder(e: Event) {
    e.preventDefault();
    e.stopPropagation();
    isCreatingFolder = true;
    newFolderName = "New Folder";
    open = true;
  }

  async function commitAddFolder() {
    if (!isCreatingFolder) return;
    isCreatingFolder = false;
    const name = newFolderName.trim();
    if (!name) return;

    try {
      let base = node.path || "/";
      if (!base.startsWith("/")) base = "/" + base;
      if (!base.endsWith("/")) base += "/";
      
      const response = await firmwareApi.createSdDirectory(base + name);
      await parseJsonResponse(response);
      
      alertStore.add(`Folder created successfully`, "success");
      if (onUploadSuccess) onUploadSuccess();
    } catch (err) {
      console.error(err);
      alertStore.add("Failed to create folder: " + sdCardStore.explain(err), "error");
    }
  }

  function handleNewFolderKeyDown(e: KeyboardEvent) {
    if (e.key === 'Enter') {
      commitAddFolder();
    } else if (e.key === 'Escape') {
      isCreatingFolder = false;
    }
  }

  

  function startUpload(folderPath: string) {
    let fp = folderPath || "/";
    if (!fp.startsWith("/")) fp = "/" + fp;
    uploadTargetFolder = fp;
    fileInputForUpload?.click();
  }

  const upload = (folderPath: string) => (requestUpload ?? startUpload)(folderPath);

  function triggerUpload(folderPath: string, e: Event) {
    e.preventDefault();
    e.stopPropagation();
    upload(folderPath);
  }

  async function handleFileSelected(e: Event) {
    const target = e.target as HTMLInputElement;
    const file = target.files?.[0];
    if (!file) return;

    isUploading = true;
    try {
      const folder = uploadTargetFolder.endsWith("/") ? uploadTargetFolder : uploadTargetFolder + "/";
      const fullPath = folder + file.name;
      const response = await firmwareApi.uploadSdFile(fullPath, file);
      
      await parseJsonResponse(response);
      
      alertStore.add("File uploaded successfully to " + fullPath, "success");
      if (onUploadSuccess) onUploadSuccess();
    } catch (err) {
      console.error(err);
      alertStore.add("Failed to upload file: " + sdCardStore.explain(err), "error");
    } finally {
      isUploading = false;
      target.value = ""; // reset input
    }
  }


  
  function getFileFullPath() {
    return node.path || ((parentPath.endsWith('/') ? parentPath : parentPath + '/') + (node.name || ''));
  }

  function isClickable(name: string | undefined) {
    if (!name) return false;
    if (allowedExtensions.length === 0) return true;
    return allowedExtensions.some(ext => name.endsWith(ext));
  }

  function handleFileClick(node: SdTreeNode) {
    if (isClickable(node.name) && onFileSelect) {
      let fullPath = node.path;
      if (!fullPath && node.name) {
        const base = parentPath.endsWith('/') ? parentPath : parentPath + '/';
        fullPath = base + node.name;
      }
      onFileSelect(fullPath);
    }
  }

  // Safe name fallback
  let displayName = $derived(node.name || (node.path === '/' ? 'SD Root' : node.path.split('/').pop() || 'Folder'));
</script>

{#snippet entry()}
  <li class="tree-item">
    {#if node.children}
      <input type="checkbox" id={toggleId} class="tree-toggle" bind:checked={open} aria-label={displayName} />
      <label for={toggleId} class="tree-label" onmouseleave={cancelDelete}>
        <Icon name="folder-closed" class="icon folder-closed-icon" />
        <Icon name="folder-open" class="icon folder-open-icon" />
        <span class="folder-name-span ellipsis">{displayName}</span>
        <div class="action-buttons">
          {#if confirmDeletePath === node.path}
            <button class="icon-action-btn confirm-yes-btn" onclick={executeDelete} title="Confirm Delete" aria-label="Confirm">
              <Icon name="check" size={14} />
            </button>
            <button class="icon-action-btn" onclick={cancelDelete} title="Cancel" aria-label="Cancel">
              <Icon name="x" size={14} />
            </button>
          {:else}
            <button class="icon-action-btn" onclick={(e) => triggerAddFolder(e)} title="New Folder" aria-label="New Folder">
              <Icon name="folder-add" size={14} />
            </button>
            <button class="icon-action-btn" onclick={(e) => triggerUpload(node.path, e)} title="Upload File" aria-label="Upload File">
              <Icon name="upload" size={14} />
            </button>
            {#if node.path !== '/'}
              <button class="icon-action-btn delete-btn" onclick={(e) => triggerDelete(node.path, true, e)} title="Delete Folder" aria-label="Delete Folder">
                <Icon name="trash" size={14} />
              </button>
            {/if}
          {/if}
        </div>
      </label>
      <div class="tree-children-wrapper">
        <ul class="tree-children">
          {#if isCreatingFolder}
            <li class="tree-item">
              <div class="file-item is-creating">
                <Icon name="folder-closed" class="icon folder-closed-icon inline-svg" />
                <input
                  type="text"
                  class="new-folder-input"
                  bind:value={newFolderName}
                  bind:this={newFolderInput}
                  onblur={commitAddFolder}
                  onkeydown={handleNewFolderKeyDown}
                />
              </div>
            </li>
          {/if}
          {#each node.children as child (nodeKey(child))}
            <FileTree node={child} isRoot={false} {allowedExtensions} {onFileSelect} parentPath={node.path || parentPath} {onUploadSuccess} requestUpload={requestUpload ?? startUpload} />
          {/each}
        </ul>
      </div>
    {:else}
      <!-- svelte-ignore a11y_no_static_element_interactions -->
      <div class="file-item" class:is-clickable={isClickable(node.name)} onmouseleave={cancelDelete}>
        {#if isClickable(node.name)}
          <button type="button" class="file-main" onclick={() => handleFileClick(node)}>
            <Icon name="file-doc" class="icon" />
            <span class="folder-name-span ellipsis">{displayName}</span>
          </button>
        {:else}
          <span class="file-main">
            <Icon name="file-doc" class="icon" />
            <span class="folder-name-span ellipsis">{displayName}</span>
          </span>
        {/if}
        <div class="action-buttons">
          {#if confirmDeletePath === getFileFullPath()}
            <button class="icon-action-btn confirm-yes-btn" onclick={executeDelete} title="Confirm Delete" aria-label="Confirm">
              <Icon name="check" size={14} />
            </button>
            <button class="icon-action-btn" onclick={cancelDelete} title="Cancel" aria-label="Cancel">
              <Icon name="x" size={14} />
            </button>
          {:else}
            <button class="icon-action-btn delete-btn" onclick={(e) => triggerDelete(getFileFullPath(), false, e)} title="Delete File" aria-label="Delete File">
              <Icon name="trash" size={14} />
            </button>
          {/if}
        </div>
      </div>
    {/if}
  </li>
{/snippet}

{#if isRoot}
  <input type="file" bind:this={fileInputForUpload} hidden onchange={handleFileSelected} />
  <div class="tree-container">
    <ul class="tree-root-ul">
      {@render entry()}
    </ul>
  </div>
{:else}
  {@render entry()}
{/if}
<style>
  /* Adapted from Uiverse.io snippet to match PicoCSS glassmorphism dark theme */
  .tree-container {
    width: 100%;
    border-radius: var(--r-ctl);
    background: var(--card2);
    padding: 1rem;
  }

  .tree-root-ul,
  .tree-children {
    list-style: none;
    padding: 0;
    margin: 0;
  }

  .tree-children {
    margin-left: 12px;
    padding-left: 0;
  }

  .tree-item {
    position: relative;
    margin-top: 4px;
    padding-left: 14px;
  }

  .tree-children > :global(.tree-item)::before {
    content: "";
    position: absolute;
    left: 0;
    top: -4px;
    bottom: 0;
    width: 1px;
    background-color: var(--muted);
    opacity: 0.3;
  }

  .tree-children > :global(.tree-item)::after {
    content: "";
    position: absolute;
    left: 0;
    top: 15px;
    width: 14px;
    height: 1px;
    background-color: var(--muted);
    opacity: 0.3;
  }

  .tree-children > :global(.tree-item:last-child)::before {
    height: 20px;
    bottom: auto;
  }

  .tree-label,
  .file-item {
    display: flex;
    align-items: center;
    gap: 8px;
    padding: 4px 8px;
    border-radius: 4px;
    font-size: 0.9rem;
    color: var(--text);
    transition: background-color 0.2s, color 0.2s;
    user-select: none;
    text-decoration: none;
    height: 32px;
  }

  .tree-label {
    cursor: pointer;
  }

  .file-item {
    opacity: 0.6; /* Dim non-clickable files by default */
  }

  .file-item.is-clickable {
    cursor: pointer;
    opacity: 1;
    color: var(--accent-text);
  }

  .tree-label:hover,
  .file-item.is-clickable:hover {
    background-color: var(--hov);
  }

  :global(.folder-open-icon) {
    display: none;
  }
  :global(.folder-closed-icon) {
    display: block;
  }

  .tree-toggle:checked ~ .tree-label :global(.folder-open-icon) {
    display: block;
    color: var(--accent-text);
  }
  
  .tree-toggle:checked ~ .tree-label :global(.folder-closed-icon) {
    display: none;
  }

  /* Visually hidden but focusable: Space toggles the folder. */
  .tree-toggle {
    position: absolute;
    opacity: 0;
    width: 1px;
    height: 1px;
    margin: 0;
    pointer-events: none;
  }

  .tree-toggle:focus-visible {
    outline: none;
  }

  .tree-toggle:focus-visible ~ .tree-label {
    outline: 3px solid var(--focus);
    outline-offset: -2px;
  }

  .file-main {
    display: flex;
    align-items: center;
    gap: 8px;
    flex: 1;
    min-width: 0;
    height: 100%;
    padding: 0;
    background: none;
    border: 0;
    color: inherit;
    font: inherit;
    text-align: left;
  }

  button.file-main {
    cursor: pointer;
  }

  .tree-children-wrapper {
    display: grid;
    grid-template-rows: 0fr;
    transition: grid-template-rows 0.2s ease-in-out;
  }

  .tree-children {
    overflow: hidden;
    padding-top: 2px;
    padding-bottom: 2px;
  }

  /* State: Open */
  .tree-toggle:checked ~ .tree-children-wrapper {
    grid-template-rows: 1fr;
  }

  .tree-label {
    display: flex;
    justify-content: space-between; /* ensures button goes to the right if we want, or we can just use gap */
    width: 100%;
  }
  .folder-name-span {
    flex-grow: 1;
  }
  .action-buttons {
    display: flex;
    gap: 4px;
  }
  .icon-action-btn {
    background: transparent;
    border: none;
    padding: 2px 4px;
    margin: 0;
    color: var(--muted);
    cursor: pointer;
    border-radius: 4px;
    display: flex;
    align-items: center;
    opacity: 0;
    transition: opacity 0.2s, background-color 0.2s, color 0.2s;
  }
  .tree-label:hover .icon-action-btn,
  .file-item:hover .icon-action-btn,
  .tree-label:focus-within .icon-action-btn,
  .file-item:focus-within .icon-action-btn,
  .tree-toggle:focus-visible ~ .tree-label .icon-action-btn {
    opacity: 1;
  }
  .icon-action-btn:hover {
    background: var(--hov) !important;
    color: var(--accent-text) !important;
  }
  .icon-action-btn.delete-btn:hover {
    background: var(--crit-f) !important;
    color: var(--crit) !important;
  }
.new-folder-input {
    background: var(--ctl);
    border: 0;
    color: var(--ctl-text);
    border-radius: var(--r-ctl);
    padding: 2px 4px;
    font-size: 0.9rem;
    height: 24px;
    outline: none;
    width: 150px;
    margin-top: 2px;
    margin-bottom: 2px;
  }

  .is-creating {
    opacity: 1;
  }
.confirm-yes-btn {
    color: var(--crit) !important;
  }
  .confirm-yes-btn:hover {
    background: var(--crit-f) !important;
  }

  @media (max-width: 768px) {
    .icon-action-btn {
      opacity: 0.8;
      padding: 6px 8px;
    }
    .tree-label, .file-item {
      height: 40px;
    }
    .icon-action-btn:active {
      opacity: 1;
    }
  }

  @media (pointer: coarse) {
    .tree-label,
    .file-item {
      height: 44px;
    }
    .icon-action-btn {
      opacity: 0.8;
      min-width: 44px;
      min-height: 44px;
      justify-content: center;
    }
  }
</style>
