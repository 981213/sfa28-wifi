// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2026 Chuanhong Guo <gch981213@gmail.com>
 *
 * Minimal ELF32 loader for SF19A28 M6251 bare-metal firmware.
 *
 * Validates that `e_entry` matches the KSEG0 alias of the DTS `memory-region`
 * and is covered by an executable file-backed `PT_LOAD` segment, logs
 * `NT_GNU_BUILD_ID` (informational only), copies `PT_LOAD` segments into
 * uncached KSEG1 DSP memory, and zeroes BSS tails.
 */

#include <linux/elf.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/string.h>

#include "sfa28_wifi.h"

#define SFA28_KSEG0_BASE	0x80000000U
#define SFA28_NT_GNU_BUILD_ID	3U

static void sfa28_parse_build_id(struct sfa28_dev *sdev,
				 const u8 *data, size_t len)
{
	size_t off = 0;

	sdev->build_id_len = 0;

	while (off <= len && len - off >= sizeof(struct elf32_note)) {
		struct elf32_note nhdr;
		u32 namesz, descsz, type;
		size_t name_off, name_pad, desc_off, desc_pad;

		/* Copy to aligned local struct to avoid unaligned access on MIPS. */
		memcpy(&nhdr, data + off, sizeof(nhdr));
		namesz = le32_to_cpu(nhdr.n_namesz);
		descsz = le32_to_cpu(nhdr.n_descsz);
		type = le32_to_cpu(nhdr.n_type);

		name_off = off + sizeof(nhdr);
		if (namesz > len - name_off)
			break;

		name_pad = (4U - (namesz & 3U)) & 3U;
		if (name_pad > (len - name_off) - namesz)
			break;
		desc_off = name_off + namesz + name_pad;

		if (descsz > len - desc_off)
			break;

		if (type == SFA28_NT_GNU_BUILD_ID &&
		    namesz == 4 &&
		    memcmp(data + name_off, "GNU\0", 4) == 0 &&
		    descsz > 0) {
			size_t copy_len = min_t(size_t, descsz,
						sizeof(sdev->build_id));

			memcpy(sdev->build_id, data + desc_off, copy_len);
			sdev->build_id_len = copy_len;
			dev_info(sdev->dev, "firmware %s build-id: %*phN\n",
				 sdev->cfg->fw_name, (int)copy_len,
				 sdev->build_id);
			return;
		}

		desc_pad = (4U - (descsz & 3U)) & 3U;
		if (desc_pad > (len - desc_off) - descsz)
			break;
		off = desc_off + descsz + desc_pad;
	}
}

int sfa28_elf_load_firmware(struct sfa28_dev *sdev)
{
	const struct firmware *fw;
	struct elf32_hdr ehdr;
	u32 expected_entry;
	u32 phoff, phentsize, phnum;
	u32 loaded_segs = 0;
	u32 max_end_off = 0;
	bool entry_covered = false;
	u32 i;
	int ret;

	ret = request_firmware(&fw, sdev->cfg->fw_name, sdev->dev);
	if (ret) {
		dev_err(sdev->dev, "request_firmware(%s) failed: %d\n",
			sdev->cfg->fw_name, ret);
		return ret;
	}

	if (fw->size < sizeof(ehdr)) {
		dev_err(sdev->dev, "%s: file too small (%zu bytes)\n",
			sdev->cfg->fw_name, fw->size);
		ret = -EINVAL;
		goto out_release;
	}

	memcpy(&ehdr, fw->data, sizeof(ehdr));
	if (memcmp(ehdr.e_ident, ELFMAG, SELFMAG) != 0 ||
	    ehdr.e_ident[EI_CLASS] != ELFCLASS32 ||
	    ehdr.e_ident[EI_DATA] != ELFDATA2LSB ||
	    le16_to_cpu(ehdr.e_type) != ET_EXEC ||
	    le16_to_cpu(ehdr.e_machine) != EM_MIPS) {
		dev_err(sdev->dev, "%s: invalid MIPS32 LE ELF header\n",
			sdev->cfg->fw_name);
		ret = -EINVAL;
		goto out_release;
	}

	expected_entry = SFA28_KSEG0_BASE | (u32)(sdev->dsp_phys & 0x1FFFFFFFU);
	if (le32_to_cpu(ehdr.e_entry) != expected_entry) {
		dev_err(sdev->dev,
			"%s: e_entry 0x%08x does not match DSP slot 0x%08x\n",
			sdev->cfg->fw_name, le32_to_cpu(ehdr.e_entry),
			expected_entry);
		ret = -EINVAL;
		goto out_release;
	}

	phoff = le32_to_cpu(ehdr.e_phoff);
	phentsize = le16_to_cpu(ehdr.e_phentsize);
	phnum = le16_to_cpu(ehdr.e_phnum);

	if (phentsize != sizeof(struct elf32_phdr) || phnum == 0 ||
	    phoff > fw->size ||
	    (size_t)phnum > (fw->size - phoff) / sizeof(struct elf32_phdr)) {
		dev_err(sdev->dev, "%s: corrupt ELF program header table\n",
			sdev->cfg->fw_name);
		ret = -EINVAL;
		goto out_release;
	}

	/* Pass 1: validate all PT_LOAD segments and log NT_GNU_BUILD_ID if present. */
	for (i = 0; i < phnum; i++) {
		struct elf32_phdr phdr;
		u32 p_type, p_offset, p_vaddr, p_filesz, p_memsz, p_flags;

		memcpy(&phdr, fw->data + phoff + (size_t)i * sizeof(phdr),
		       sizeof(phdr));
		p_type = le32_to_cpu(phdr.p_type);
		p_offset = le32_to_cpu(phdr.p_offset);
		p_vaddr = le32_to_cpu(phdr.p_vaddr);
		p_filesz = le32_to_cpu(phdr.p_filesz);
		p_memsz = le32_to_cpu(phdr.p_memsz);
		p_flags = le32_to_cpu(phdr.p_flags);

		if (p_type == PT_NOTE) {
			if (p_offset <= fw->size && p_filesz <= fw->size - p_offset)
				sfa28_parse_build_id(sdev, fw->data + p_offset,
						     p_filesz);
			continue;
		}

		if (p_type != PT_LOAD)
			continue;

		if (p_memsz == 0) {
			if (p_filesz > 0) {
				dev_err(sdev->dev,
					"%s: PT_LOAD[%u] has p_filesz=%u with p_memsz=0\n",
					sdev->cfg->fw_name, i, p_filesz);
				ret = -EINVAL;
				goto out_release;
			}
			continue;
		}

		if (p_filesz > p_memsz ||
		    p_offset > fw->size ||
		    p_filesz > fw->size - p_offset) {
			dev_err(sdev->dev, "%s: PT_LOAD[%u] exceeds file bounds\n",
				sdev->cfg->fw_name, i);
			ret = -EINVAL;
			goto out_release;
		}

		if (p_vaddr < expected_entry) {
			dev_err(sdev->dev,
				"%s: PT_LOAD[%u] vaddr 0x%08x below slot 0x%08x\n",
				sdev->cfg->fw_name, i, p_vaddr, expected_entry);
			ret = -EINVAL;
			goto out_release;
		}

		if ((u64)(p_vaddr - expected_entry) + p_memsz > sdev->dsp_mem_size) {
			dev_err(sdev->dev,
				"%s: PT_LOAD[%u] (0x%08x + 0x%x) exceeds DSP memory (0x%pa)\n",
				sdev->cfg->fw_name, i, p_vaddr, p_memsz,
				&sdev->dsp_mem_size);
			ret = -ENOSPC;
			goto out_release;
		}

		if ((p_flags & PF_X) &&
		    p_vaddr <= expected_entry &&
		    expected_entry - p_vaddr < p_filesz &&
		    p_filesz - (expected_entry - p_vaddr) >= 4)
			entry_covered = true;

		loaded_segs++;
	}

	if (loaded_segs == 0 || !entry_covered) {
		dev_err(sdev->dev,
			"%s: missing executable file-backed PT_LOAD covering entry 0x%08x\n",
			sdev->cfg->fw_name, expected_entry);
		ret = -EINVAL;
		goto out_release;
	}

	/* Pass 2: copy PT_LOAD segments into uncached KSEG1 DSP RAM and zero BSS. */
	for (i = 0; i < phnum; i++) {
		struct elf32_phdr phdr;
		u32 p_type, p_offset, p_vaddr, p_filesz, p_memsz;
		u32 dst_off;

		memcpy(&phdr, fw->data + phoff + (size_t)i * sizeof(phdr),
		       sizeof(phdr));
		p_type = le32_to_cpu(phdr.p_type);
		p_offset = le32_to_cpu(phdr.p_offset);
		p_vaddr = le32_to_cpu(phdr.p_vaddr);
		p_filesz = le32_to_cpu(phdr.p_filesz);
		p_memsz = le32_to_cpu(phdr.p_memsz);

		if (p_type != PT_LOAD || p_memsz == 0)
			continue;

		dst_off = p_vaddr - expected_entry;
		if (p_filesz > 0)
			memcpy_toio(sdev->dsp_mem + dst_off,
				    fw->data + p_offset, p_filesz);
		if (p_memsz > p_filesz)
			memset_io(sdev->dsp_mem + dst_off + p_filesz,
				  0, p_memsz - p_filesz);

		if (dst_off + p_memsz > max_end_off)
			max_end_off = dst_off + p_memsz;
	}

	/* Ensure all uncached writes reach DDR before releasing M6251 reset. */
	wmb();

	dev_info(sdev->dev,
		 "loaded %s (%u PT_LOAD segs, image span %u bytes -> phys %pa)\n",
		 sdev->cfg->fw_name, loaded_segs, max_end_off, &sdev->dsp_phys);
	ret = 0;

out_release:
	release_firmware(fw);
	return ret;
}
